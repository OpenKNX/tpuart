#ifdef TPUART_EMULATOR

#include "TPUart/Emulator/Bus/Tcp.h"

#if TPUART_EMULATOR_TCP

    #include <Arduino.h> // millis() - nur für die Wartezeit vor dem Neuaufbau
    #include <stdio.h>
    #include <string.h>

    #ifdef _WIN32
        #ifndef WIN32_LEAN_AND_MEAN
            #define WIN32_LEAN_AND_MEAN
        #endif
        #ifndef NOMINMAX
            #define NOMINMAX
        #endif
        #include <winsock2.h>
        #include <ws2tcpip.h>
        #ifdef _MSC_VER
            #pragma comment(lib, "ws2_32") // MinGW/gcc braucht stattdessen -lws2_32 beim Linken
        #endif
    #else
        #include <errno.h>
        #include <fcntl.h>
        #include <netdb.h>
        #include <netinet/in.h>
        #include <netinet/tcp.h>
        #include <poll.h>
        #include <sys/socket.h>
        #include <unistd.h>
    #endif

    #include "TPUart/Emulator/Abstract.h"

namespace TPUart
{
namespace Emulator
{
namespace Bus
{

static_assert(TPUART_EMULATOR_BUS_SLOTS >= 1, "TPUART_EMULATOR_BUS_SLOTS muss mindestens 1 sein");
static_assert(TPUART_EMULATOR_TCP_RX_BUFFER >= 3 + TPUART_BUFFER_SIZE,
              "TPUART_EMULATOR_TCP_RX_BUFFER muss eine längste Nachricht fassen (3 + 263)");
static_assert(TPUART_EMULATOR_TCP_TX_BUFFER >= 3 + Tcp::NAME_LENGTH_MAX + 3 + TPUART_BUFFER_SIZE,
              "TPUART_EMULATOR_TCP_TX_BUFFER muss das Hallo und eine längste Nachricht fassen");

namespace
{

    #ifdef _WIN32
using SocketHandle = SOCKET;
constexpr intptr_t NO_SOCKET = (intptr_t)INVALID_SOCKET;

// Winsock wird einmal gestartet, solange es eine Tcp gibt.
int g_winsockUsers = 0;

void startSockets()
{
    if (g_winsockUsers++ == 0)
    {
        WSADATA data;
        WSAStartup(MAKEWORD(2, 2), &data);
    }
}

void stopSockets()
{
    if (--g_winsockUsers == 0) WSACleanup();
}

bool wouldBlock()
{
    int error = WSAGetLastError();
    return error == WSAEWOULDBLOCK || error == WSAEINTR;
}

bool connectPending()
{
    int error = WSAGetLastError();
    return error == WSAEWOULDBLOCK || error == WSAEINPROGRESS;
}

void closeHandle(SocketHandle handle)
{
    closesocket(handle);
}

bool setNonBlocking(SocketHandle handle)
{
    u_long on = 1;
    return ioctlsocket(handle, FIONBIO, &on) == 0;
}
    #else
using SocketHandle = int;
constexpr intptr_t NO_SOCKET = -1;

void startSockets() {}
void stopSockets() {}

bool wouldBlock()
{
    return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
}

bool connectPending()
{
    return errno == EINPROGRESS || errno == EINTR;
}

void closeHandle(SocketHandle handle)
{
    close(handle);
}

bool setNonBlocking(SocketHandle handle)
{
    int flags = fcntl(handle, F_GETFL, 0);
    return flags >= 0 && fcntl(handle, F_SETFL, flags | O_NONBLOCK) == 0;
}
    #endif

// Ein abgebrochener Partner darf den Prozess nicht mit SIGPIPE beenden: Linux nimmt die Sendeoption, macOS die
// Socketoption (siehe connected()).
    #ifdef MSG_NOSIGNAL
constexpr int SEND_FLAGS = MSG_NOSIGNAL;
    #else
constexpr int SEND_FLAGS = 0;
    #endif

SocketHandle handleOf(intptr_t socket)
{
    return (SocketHandle)socket;
}

} // namespace

Tcp::Tcp(uint16_t port, const char *ip)
    : _port(port)
{
    startSockets();

    // Eine zu lange Angabe ist keine gültige IP - sie bleibt leer, und jeder Verbindungsversuch scheitert.
    _ip[0] = '\0';
    if (ip != nullptr && strlen(ip) < sizeof(_ip)) strcpy(_ip, ip);

    for (Connection &connection : _connections)
    {
        connection._chip = nullptr;
        connection._socket = NO_SOCKET;
        connection._state = State::Detached;
    }
}

Tcp::~Tcp()
{
    for (Connection &connection : _connections)
    {
        if (connection._chip == nullptr) continue;

        Emulator::Abstract *chip = connection._chip;
        closeSocket(connection);
        connection._chip = nullptr;
        connection._state = State::Detached;
        chip->attach(nullptr);
    }

    stopSockets();
}

bool Tcp::attach(Emulator::Abstract &chip, const char *name)
{
    if (slotOf(chip) >= 0) return true;

    size_t nameLength = name != nullptr ? strlen(name) : 0;
    if (nameLength > NAME_LENGTH_MAX) return false;

    for (Connection &connection : _connections)
    {
        if (connection._chip != nullptr) continue;

        connection._chip = &chip;
        connection._socket = NO_SOCKET;
        connection._state = State::Waiting;
        connection._retryAt = millis(); // der erste Versuch ohne Wartezeit
        connection._broken = false;
        if (nameLength > 0) memcpy(connection._name, name, nameLength);
        connection._nameLength = (uint8_t)nameLength;
        connection._rxLength = 0;
        connection._skip = 0;
        connection._txLength = 0;
        connection._open = false;
        connection._lineFree = false;
        connection._counters = Counters{};

        // Ohne Verbindung keine Spannung: erst stromlos (ein wartendes Telegramm verfällt damit), dann die Linie - so
        // geht beim Anhängen nichts auf eine Linie, die noch nicht steht.
        if (chip.busVoltage()) chip.busVoltage(false);
        chip.attach(this);
        return true;
    }

    return false;
}

void Tcp::detach(Emulator::Abstract &chip)
{
    int slot = slotOf(chip);
    if (slot < 0) return;

    Connection &connection = _connections[slot];
    closeSocket(connection);
    connection._chip = nullptr;
    connection._state = State::Detached;
    chip.attach(nullptr);
}

void Tcp::loop()
{
    for (Connection &connection : _connections)
    {
        if (connection._chip == nullptr) continue;

        if (connection._state == State::Waiting && (int32_t)(millis() - connection._retryAt) >= 0)
            startConnect(connection);
        else if (connection._state == State::Connecting)
            checkConnect(connection);

        if (connection._state != State::Connected) continue;

        // Erst hinaus, was wartet, dann lesen und zustellen, dann hinaus, was das Zustellen ausgelöst hat (etwa ein
        // Telegramm, das auf die freie Linie wartete).
        flush(connection);
        receive(connection);
        process(connection);
        flush(connection);

        if (connection._broken) disconnect(connection);
    }
}

Tcp::State Tcp::state(const Emulator::Abstract &chip) const
{
    int slot = slotOf(chip);
    return slot < 0 ? State::Detached : _connections[slot]._state;
}

Tcp::Counters Tcp::counters(const Emulator::Abstract &chip) const
{
    int slot = slotOf(chip);
    return slot < 0 ? Counters{} : _connections[slot]._counters;
}

size_t Tcp::queued(const Emulator::Abstract &chip) const
{
    int slot = slotOf(chip);
    return slot < 0 ? 0 : _connections[slot]._txLength;
}

// Ein eigenes Telegramm: als 01h hinaus und sofort, noch in diesem Aufruf, quittiert (Entscheid "Bus::Tcp quittiert alles
// selbst", L_Data.con ist immer positiv) - auch ein Rahmen, den Virtual als ungültig verwirft und zählt. FFh statt CCh nur,
// wenn es gar nicht hinauskommt (keine Verbindung, Abbruch erkannt, Sendepuffer voll) - der Emulator wiederholt dann sofort
// (wieder hierher, begrenzt durch seinen NACK-Zähler) und meldet zuletzt ein negatives L_Data.con. Gesendet wird erst in
// loop(): hier kein Socketaufruf, also auch kein Abbruch mitten im Senden des Emulators.
void Tcp::telegram(Emulator::Abstract &from, const uint8_t *data, uint16_t length)
{
    int slot = slotOf(from);
    bool queuedOut = false;
    if (slot >= 0 && data != nullptr && length >= 1 && length <= TPUART_BUFFER_SIZE)
    {
        Connection &connection = _connections[slot];
        if (connection._state == State::Connected && !connection._broken &&
            enqueue(connection, MESSAGE_TELEGRAM, data, length))
        {
            connection._counters._telegramsOut++;
            queuedOut = true;
        }
    }

    uint8_t value = queuedOut ? ACKNOWLEDGE_ACK : ACKNOWLEDGE_NONE;
    if (value != ACKNOWLEDGE_ACK && slot >= 0) _connections[slot]._counters._unconfirmed++;

    from.busAcknowledge(value);
}

// Die Antwort des Emulators auf ein Telegramm von Virtual geht nicht hinaus (Virtual erwartet keine), sie wird gezählt.
// Sie zeigt aber, dass der Emulator das Telegramm abgeschlossen hat: die Linie ist für ihn wieder frei. Zugestellt wird
// das erst in loop() - hier nur vormerken, damit keine Zustellung aus einem Rückruf heraus läuft.
void Tcp::acknowledge(Emulator::Abstract &from, uint8_t value)
{
    (void)value;

    int slot = slotOf(from);
    if (slot < 0) return;

    Connection &connection = _connections[slot];
    connection._counters._acknowledgesDiscarded++;

    // Eine Antwort ohne offenes Telegramm hat nichts abzuschließen.
    if (!connection._open) return;

    connection._open = false;
    connection._lineFree = true;
}

int Tcp::slotOf(const Emulator::Abstract &chip) const
{
    for (int i = 0; i < TPUART_EMULATOR_BUS_SLOTS; i++)
        if (_connections[i]._chip == &chip) return i;

    return -1;
}

void Tcp::startConnect(Connection &connection)
{
    char service[8];
    snprintf(service, sizeof(service), "%u", (unsigned)_port);

    // Nur numerische Adressen: eine Namensauflösung könnte blockieren.
    addrinfo hints;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_protocol = IPPROTO_TCP;
    hints.ai_flags = AI_NUMERICHOST | AI_NUMERICSERV;

    addrinfo *address = nullptr;
    if (_ip[0] == '\0' || getaddrinfo(_ip, service, &hints, &address) != 0 || address == nullptr)
    {
        if (address != nullptr) freeaddrinfo(address);
        disconnect(connection);
        return;
    }

    SocketHandle handle = socket(address->ai_family, address->ai_socktype, address->ai_protocol);
    if ((intptr_t)handle == NO_SOCKET)
    {
        freeaddrinfo(address);
        disconnect(connection);
        return;
    }

    connection._socket = (intptr_t)handle;
    if (!setNonBlocking(handle))
    {
        freeaddrinfo(address);
        disconnect(connection);
        return;
    }

    int result = ::connect(handle, address->ai_addr, (int)address->ai_addrlen);
    bool pending = result != 0 && connectPending();
    freeaddrinfo(address);

    if (result == 0) connected(connection);
    else if (pending) connection._state = State::Connecting;
    else disconnect(connection);
}

// Ein nicht blockierender Aufbau ist fertig, wenn der Socket schreibbar wird oder einen Fehler meldet; ob er gelang, sagt
// SO_ERROR. POSIX fragt mit poll() - select() wäre dort für Deskriptoren ab FD_SETSIZE undefiniert. Windows bleibt bei
// select(): sein fd_set ist eine gezählte Liste ohne diese Grenze, und das Scheitern eines Aufbaus meldet es verlässlich als
// Ausnahme (WSAPoll meldete einen abgewiesenen Aufbau in älteren Windows-Fassungen gar nicht).
void Tcp::checkConnect(Connection &connection)
{
    SocketHandle handle = handleOf(connection._socket);

    #ifdef _WIN32
    fd_set writable;
    fd_set exceptions;
    FD_ZERO(&writable);
    FD_ZERO(&exceptions);
    FD_SET(handle, &writable);
    FD_SET(handle, &exceptions);
    timeval immediately = {0, 0};

    int ready = select(0, nullptr, &writable, &exceptions, &immediately);
    if (ready == 0) return;
    bool failed = ready < 0 || FD_ISSET(handle, &exceptions);
    #else
    pollfd entry;
    entry.fd = handle;
    entry.events = POLLOUT;
    entry.revents = 0;

    int ready = poll(&entry, 1, 0);
    if (ready == 0) return;
    bool failed = ready < 0 || (entry.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0;
    if (!failed && (entry.revents & POLLOUT) == 0) return;
    #endif

    int error = 0;
    socklen_t errorLength = sizeof(error);
    if (failed || getsockopt(handle, SOL_SOCKET, SO_ERROR, (char *)&error, &errorLength) != 0 || error != 0)
    {
        disconnect(connection);
        return;
    }

    connected(connection);
}

void Tcp::connected(Connection &connection)
{
    SocketHandle handle = handleOf(connection._socket);

    int on = 1;
    setsockopt(handle, IPPROTO_TCP, TCP_NODELAY, (const char *)&on, sizeof(on));
    #ifdef SO_NOSIGPIPE
    setsockopt(handle, SOL_SOCKET, SO_NOSIGPIPE, (const char *)&on, sizeof(on));
    #endif

    connection._state = State::Connected;
    connection._counters._connects++;

    // Das Hallo ist die allererste Nachricht - der Sendepuffer ist leer, seit die letzte Verbindung schloss. Die
    // Busspannung bleibt aus, bis Virtual 03h schickt.
    if (connection._nameLength > 0)
        enqueue(connection, MESSAGE_HELLO, (const uint8_t *)connection._name, connection._nameLength);
}

// Abbruch oder gescheiterter Versuch: Socket zu, alles Gepufferte fort, der Emulator wird stromlos, der nächste Versuch
// folgt nach der Wartezeit.
void Tcp::disconnect(Connection &connection)
{
    closeSocket(connection);
    connection._state = State::Waiting;
    connection._retryAt = millis() + TPUART_EMULATOR_TCP_RECONNECT_MS;
    connection._broken = false;
    connection._rxLength = 0;
    connection._skip = 0;
    connection._txLength = 0;
    connection._open = false;

    // Hatte er ein Quittungsfenster offen, antwortet er dabei FFh - das trifft auf kein offenes Telegramm mehr.
    if (connection._chip->busVoltage()) connection._chip->busVoltage(false);
    connection._lineFree = false;
}

void Tcp::closeSocket(Connection &connection)
{
    if (connection._socket == NO_SOCKET) return;

    closeHandle(handleOf(connection._socket));
    connection._socket = NO_SOCKET;
}

// Gibt dem Socket, was er nimmt; der Rest bleibt für den nächsten Durchlauf (Teilsendung).
void Tcp::flush(Connection &connection)
{
    while (connection._txLength > 0 && !connection._broken)
    {
        int sent = (int)send(handleOf(connection._socket), (const char *)connection._tx, (int)connection._txLength,
                             SEND_FLAGS);
        if (sent > 0)
        {
            connection._txLength -= (size_t)sent;
            memmove(connection._tx, connection._tx + sent, connection._txLength);
            continue;
        }

        if (sent < 0 && wouldBlock()) return;

        connection._broken = true;
    }
}

// Liest, was der Socket hat und in den Empfangspuffer passt. Ist er voll (ein Telegramm wartet auf die Antwort des
// Emulators), bleibt der Rest im Socket.
void Tcp::receive(Connection &connection)
{
    while (!connection._broken && connection._rxLength < sizeof(connection._rx))
    {
        int received = (int)recv(handleOf(connection._socket), (char *)connection._rx + connection._rxLength,
                                 (int)(sizeof(connection._rx) - connection._rxLength), 0);
        if (received > 0)
        {
            connection._rxLength += (size_t)received;
            continue;
        }

        if (received < 0 && wouldBlock()) return;

        connection._broken = true; // 0: Virtual hat geschlossen; sonst ein Fehler
    }
}

// Zerlegt den Empfangspuffer in Nachrichten, auch über Stückgrenzen hinweg und mehrere in einem Stück. Ein Telegramm wird
// erst zugestellt, wenn der Emulator auf das vorige geantwortet hat und "Linie frei" bei ihm ist - bis dahin wartet es
// samt allem dahinter (die Reihenfolge der Nachrichten bleibt).
void Tcp::process(Connection &connection)
{
    deliverLineFree(connection);

    size_t position = 0;
    while (true)
    {
        size_t available = connection._rxLength - position;

        if (connection._skip > 0)
        {
            size_t skipped = connection._skip < available ? connection._skip : available;
            position += skipped;
            connection._skip -= skipped;
            if (connection._skip > 0) break;
            continue;
        }

        if (available < 2) break;

        size_t length = (size_t)((connection._rx[position] << 8) | connection._rx[position + 1]); // Typ und Nutzdaten

        // Falsche Länge: 0 trägt nicht einmal den Typ, über 1 + 263 ist kein Telegramm. Ignoriert und gezählt; eine
        // überlange wird ganz überlesen, damit die Zerlegung dahinter wieder stimmt.
        if (length == 0 || length > 1 + TPUART_BUFFER_SIZE)
        {
            connection._counters._ignored++;
            position += 2;
            connection._skip = length;
            continue;
        }

        if (available < 2 + length) break;

        uint8_t type = connection._rx[position + 2];
        const uint8_t *payload = connection._rx + position + 3;
        size_t payloadLength = length - 1;

        if (type == MESSAGE_TELEGRAM && payloadLength >= 1)
        {
            if (connection._open) break; // die Antwort auf das vorige steht noch aus

            deliverLineFree(connection);
            position += 2 + length;
            connection._open = true;
            connection._counters._telegramsIn++;

            // Antwortet er sofort (Host hört nicht zu, Busmonitor, stromlos), ist _open danach schon wieder zu. Der
            // Puffer bleibt bis nach der Schleife unverändert, payload also gültig.
            connection._chip->busTelegram(payload, (uint16_t)payloadLength);
            continue;
        }

        position += 2 + length;

        if (type == MESSAGE_BUS_VOLTAGE && payloadLength == 1 && payload[0] <= 1)
        {
            bool on = payload[0] == 1;
            if (connection._chip->busVoltage() != on) connection._chip->busVoltage(on);

            // Stromlos ist ein offenes Fenster verfallen (FFh, oben verworfen) - ein stromloser Chip sieht keine Linie.
            if (!on) connection._lineFree = false;
        }
        else if (type == MESSAGE_ACKNOWLEDGE)
            connection._counters._acknowledgesIgnored++;
        else
            connection._counters._ignored++; // Hallo von der Linie, unbekannter Typ, falsche Nutzdatenlänge
    }

    connection._rxLength -= position;
    memmove(connection._rx, connection._rx + position, connection._rxLength);

    deliverLineFree(connection);
}

// "Linie frei" an den Emulator: das fremde Telegramm ist abgeschlossen, ein wartendes eigenes geht jetzt hinaus (und kommt
// über telegram() sofort quittiert zurück).
void Tcp::deliverLineFree(Connection &connection)
{
    if (!connection._lineFree || connection._open) return;

    connection._lineFree = false;
    connection._chip->busAcknowledge(ACKNOWLEDGE_NONE);
}

bool Tcp::enqueue(Connection &connection, uint8_t type, const uint8_t *payload, size_t length)
{
    if (connection._txLength + 3 + length > sizeof(connection._tx)) return false;

    uint8_t *out = connection._tx + connection._txLength;
    out[0] = (uint8_t)((length + 1) >> 8);
    out[1] = (uint8_t)(length + 1);
    out[2] = type;
    memcpy(out + 3, payload, length);
    connection._txLength += 3 + length;
    return true;
}

} // namespace Bus
} // namespace Emulator
} // namespace TPUart

#endif // TPUART_EMULATOR_TCP

#endif // TPUART_EMULATOR
