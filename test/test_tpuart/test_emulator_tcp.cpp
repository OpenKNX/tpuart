// TESTS VON BUS::TCP (Schritt 6): G31-G36 in der Fassung TCP mit Auto-Ack, "nur IP und Port" und mehreren Emulatoren
// an einem Bus::Tcp, dazu "Linie frei", Teilsendungen und ein Durchstich gegen das echte Virtual, der nur auf Anforderung
// läuft (Umgebungsvariable TPUART_EMULATOR_VIRTUAL=host:port[:name]).
//
// NUR NATIV. Das Gegenüber ist ein kleiner TCP-Server im Testprozess (Loopback, Port 0 -> getsockname), nicht
// blockierend wie Bus::Tcp selbst, und verhält sich wie Virtual: es schickt nach dem Annehmen sofort 03h, verteilt jedes
// 01h an alle Verbindungen außer dem Absender und kann die Spannung schalten, eine Verbindung schließen, das Lesen
// anhalten und Müll oder Stücke schicken. Getrieben wird alles aus einer Schleife (Emulator bzw. Treiber, tcp.loop(),
// Gegenüber); jede Warteschleife hat eine kleine Grenze, nichts schläft.
//
// Die Vorrichtungen leben auf dem Heap und werden in tearDown() freigegeben (releaseEmulatorTcpRig()): schlägt eine
// Prüfung fehl, springt Unity per longjmp aus dem Fall und überspringt jeden Destruktor.

#include "EmulatorRig.h"
#include "TPUart/Emulator/Bus/Tcp.h"

#if !defined(ARDUINO) && TPUART_EMULATOR_TCP

    #include <chrono>
    #include <stdlib.h>
    #include <thread>

    #ifdef _WIN32
        #ifndef WIN32_LEAN_AND_MEAN
            #define WIN32_LEAN_AND_MEAN
        #endif
        #ifndef NOMINMAX
            #define NOMINMAX
        #endif
        #include <winsock2.h>
        #include <ws2tcpip.h>
    #else
        #include <errno.h>
        #include <fcntl.h>
        #include <netinet/in.h>
        #include <netinet/tcp.h>
        #include <sys/socket.h>
        #include <unistd.h>
    #endif

namespace
{

using Tcp = TPUart::Emulator::Bus::Tcp;

constexpr uint8_t CON_POSITIVE = 0x8B;
constexpr uint8_t RESET_INDICATION = 0x03;

// ---------------------------------------------------------------------------------------------------
// Sockets des Gegenübers
// ---------------------------------------------------------------------------------------------------

    #ifdef _WIN32
using PeerSocket = SOCKET;
const PeerSocket NO_PEER_SOCKET = INVALID_SOCKET;

void peerClose(PeerSocket socket)
{
    closesocket(socket);
}

bool peerWouldBlock()
{
    return WSAGetLastError() == WSAEWOULDBLOCK;
}

void peerNonBlocking(PeerSocket socket)
{
    u_long on = 1;
    ioctlsocket(socket, FIONBIO, &on);
}
    #else
using PeerSocket = int;
const PeerSocket NO_PEER_SOCKET = -1;

void peerClose(PeerSocket socket)
{
    close(socket);
}

bool peerWouldBlock()
{
    return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
}

void peerNonBlocking(PeerSocket socket)
{
    fcntl(socket, F_SETFL, fcntl(socket, F_GETFL, 0) | O_NONBLOCK);
}
    #endif

    #ifdef MSG_NOSIGNAL
constexpr int PEER_SEND_FLAGS = MSG_NOSIGNAL;
    #else
constexpr int PEER_SEND_FLAGS = 0;
    #endif

// Eine ganze Nachricht: [Länge 2 Byte big-endian][Typ][Nutzdaten].
Bytes message(uint8_t type, const Bytes &payload = {})
{
    size_t length = payload.size() + 1;
    Bytes data = {(uint8_t)(length >> 8), (uint8_t)length, type};
    data.insert(data.end(), payload.begin(), payload.end());
    return data;
}

Bytes text(const char *value)
{
    return Bytes(value, value + strlen(value));
}

struct PeerMessage
{
    uint8_t _type;
    Bytes _payload;
};

struct PeerClient
{
    PeerSocket _socket;
    Bytes _in;                          // noch nicht zerlegt
    std::vector<PeerMessage> _messages; // alles, was ankam, in Reihenfolge
    size_t _bytes = 0;                  // alle empfangenen Bytes
    bool _closed = false;
};

// Das Test-Gegenüber: ein Loopback-Server, der sich wie die Linie von Virtual verhält.
struct Peer
{
    PeerSocket _listener = NO_PEER_SOCKET;
    uint16_t _port = 0;
    std::vector<PeerClient> _clients;

    int _voltageOnAccept = 1; // 03h direkt nach dem Annehmen: 1 an, 0 aus, -1 keines
    bool _distribute = true;  // 01h an alle übrigen Verbindungen
    bool _reading = true;     // false: das Gegenüber liest nicht (Gegendruck)

    int _receiveBuffer = 0; // SO_RCVBUF für angenommene Verbindungen, 0 = Vorgabe des Systems

    // receiveBuffer > 0 setzt SO_RCVBUF am Lauscher, bevor er lauscht - angenommene Verbindungen erben ihn.
    explicit Peer(int receiveBuffer = 0)
        : _receiveBuffer(receiveBuffer)
    {
    #ifdef _WIN32
        WSADATA data;
        WSAStartup(MAKEWORD(2, 2), &data);
    #endif
        startListening(0); // ein freier Port
    }

    void startListening(uint16_t port)
    {
        _listener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        TEST_ASSERT_TRUE_MESSAGE(_listener != NO_PEER_SOCKET, "Gegenüber: socket");
        int on = 1;
        setsockopt(_listener, SOL_SOCKET, SO_REUSEADDR, (const char *)&on, sizeof(on));
        if (_receiveBuffer > 0)
            setsockopt(_listener, SOL_SOCKET, SO_RCVBUF, (const char *)&_receiveBuffer, sizeof(_receiveBuffer));

        sockaddr_in address;
        memset(&address, 0, sizeof(address));
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(port);
        TEST_ASSERT_EQUAL_INT_MESSAGE(0, bind(_listener, (sockaddr *)&address, sizeof(address)), "Gegenüber: bind");
        TEST_ASSERT_EQUAL_INT_MESSAGE(0, listen(_listener, 8), "Gegenüber: listen");

        socklen_t length = sizeof(address);
        getsockname(_listener, (sockaddr *)&address, &length);
        _port = ntohs(address.sin_port);
        peerNonBlocking(_listener);
    }

    // Lauscht nicht mehr: ein Verbindungsaufbau auf den Port wird abgewiesen.
    void stopListening()
    {
        if (_listener == NO_PEER_SOCKET) return;
        peerClose(_listener);
        _listener = NO_PEER_SOCKET;
    }

    ~Peer()
    {
        for (PeerClient &client : _clients)
            if (!client._closed) peerClose(client._socket);
        if (_listener != NO_PEER_SOCKET) peerClose(_listener);
    #ifdef _WIN32
        WSACleanup();
    #endif
    }

    size_t open() const
    {
        size_t count = 0;
        for (const PeerClient &client : _clients)
            if (!client._closed) count++;
        return count;
    }

    void send(size_t index, const Bytes &data)
    {
        PeerClient &client = _clients[index];
        size_t done = 0;
        for (int attempt = 0; done < data.size() && attempt < 1000; attempt++)
        {
            int sent = (int)::send(client._socket, (const char *)data.data() + done, (int)(data.size() - done), PEER_SEND_FLAGS);
            if (sent > 0) done += (size_t)sent;
            else if (sent < 0 && !peerWouldBlock()) break;
        }
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(data.size(), done, "Gegenüber: senden");
    }

    void voltage(size_t index, bool on) { send(index, message(Tcp::MESSAGE_BUS_VOLTAGE, {(uint8_t)(on ? 1 : 0)})); }

    void closeClient(size_t index)
    {
        PeerClient &client = _clients[index];
        if (client._closed) return;
        peerClose(client._socket);
        client._closed = true;
    }

    void poll()
    {
        while (_listener != NO_PEER_SOCKET)
        {
            PeerSocket accepted = accept(_listener, nullptr, nullptr);
            if (accepted == NO_PEER_SOCKET) break;

            peerNonBlocking(accepted);
            int on = 1;
            setsockopt(accepted, IPPROTO_TCP, TCP_NODELAY, (const char *)&on, sizeof(on));
            PeerClient client;
            client._socket = accepted;
            _clients.push_back(client);
            if (_voltageOnAccept >= 0) voltage(_clients.size() - 1, _voltageOnAccept == 1);
        }

        if (!_reading) return;

        for (size_t i = 0; i < _clients.size(); i++)
        {
            PeerClient &client = _clients[i];
            if (client._closed) continue;

            uint8_t buffer[4096];
            while (true)
            {
                int received = (int)recv(client._socket, (char *)buffer, sizeof(buffer), 0);
                if (received > 0)
                {
                    client._in.insert(client._in.end(), buffer, buffer + received);
                    client._bytes += (size_t)received;
                    continue;
                }
                if (received < 0 && peerWouldBlock()) break;
                peerClose(client._socket); // Bus::Tcp hat geschlossen
                client._closed = true;
                break;
            }

            while (client._in.size() >= 2)
            {
                size_t length = (size_t)((client._in[0] << 8) | client._in[1]);
                if (length == 0 || client._in.size() < 2 + length) break;

                Bytes whole(client._in.begin(), client._in.begin() + 2 + length);
                PeerMessage received;
                received._type = whole[2];
                received._payload = Bytes(whole.begin() + 3, whole.end());
                client._messages.push_back(received);
                client._in.erase(client._in.begin(), client._in.begin() + 2 + length);

                // Wie Virtual: jede Verbindung bekommt jedes Telegramm außer dem eigenen.
                if (_distribute && received._type == Tcp::MESSAGE_TELEGRAM)
                    for (size_t j = 0; j < _clients.size(); j++)
                        if (j != i && !_clients[j]._closed) send(j, whole);
            }
        }
    }

    // Die Verbindung, deren Hallo diesen Namen trug - die Reihenfolge des Annehmens muss nicht die des Anhängens sein.
    size_t clientNamed(const char *name) const
    {
        for (size_t i = 0; i < _clients.size(); i++)
            if (!_clients[i]._messages.empty() && _clients[i]._messages[0]._type == Tcp::MESSAGE_HELLO &&
                _clients[i]._messages[0]._payload == text(name))
                return i;
        TEST_FAIL_MESSAGE("keine Verbindung mit diesem Namen");
        return 0;
    }

    std::vector<Bytes> telegramsFrom(size_t index) const
    {
        std::vector<Bytes> result;
        for (const PeerMessage &received : _clients[index]._messages)
            if (received._type == Tcp::MESSAGE_TELEGRAM) result.push_back(received._payload);
        return result;
    }
};

// ---------------------------------------------------------------------------------------------------
// Vorrichtung
// ---------------------------------------------------------------------------------------------------

// Reihenfolge der Member ist Absicht: zerstört wird von unten nach oben, die Tcp also zuerst (sie hängt die Emulatoren
// ab, die dann noch leben), das Gegenüber zuletzt.
struct TcpRig
{
    Peer _peer;
    std::vector<std::unique_ptr<EmulatorChip>> _chips;
    std::vector<std::unique_ptr<Node>> _nodes;
    std::unique_ptr<Tcp> _tcp;

    explicit TcpRig(int receiveBuffer = 0)
        : _peer(receiveBuffer)
    {
        Timer::instance().setInterval(0);
        _tcp.reset(new Tcp(_peer._port));
    }

    // Ein Emulator ohne Treiber, Host hört mit der gestrappten Baudrate zu.
    EmulatorChip &chip(const char *name = nullptr)
    {
        _chips.emplace_back(makeChip(NCN5130_KIND));
        EmulatorChip &chip = *_chips.back();
        chip.hostBegin(19200);
        TEST_ASSERT_TRUE(_tcp->attach(chip, name));
        return chip;
    }

    Node &node(uint16_t address, const char *name = nullptr)
    {
        _nodes.emplace_back(new Node(NCN5130_KIND));
        Node &node = *_nodes.back();
        node._dll.setOwnAddress(address);
        TEST_ASSERT_TRUE(_tcp->attach(*node._chip, name));
        return node;
    }

    // Ein Schritt: 50 µs gestellte Zeit, Treiber, Linie, Gegenüber.
    void step()
    {
        tpuartNativeClockUs() += 50;
        for (auto &node : _nodes)
        {
            node->_dll.tick();
            node->_dll.loop();
        }
        _tcp->loop();
        _peer.poll();
    }

    void steps(uint32_t count)
    {
        for (uint32_t i = 0; i < count; i++)
            step();
    }

    // Wartet, bis die Bedingung gilt: mindestens limit Schritte und mindestens 300 ms echte Zeit, bevor der Fall scheitert.
    // Auf Loopback braucht ein Byte wenige Schritte, aber wie viele, hängt am System (unter WSL mit gespiegeltem Netz dauert
    // manches einige Millisekunden) - die echte Zeit als Untergrenze macht das unabhängig davon. Im Erfolgsfall endet die
    // Schleife sofort.
    template <typename Condition> void waitFor(Condition condition, const char *message, uint32_t limit = 4000)
    {
        std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
        for (uint32_t i = 0;; i++)
        {
            if (condition()) return;
            if (i >= limit && std::chrono::steady_clock::now() - start > std::chrono::milliseconds(300)) break;
            step();
        }
        TEST_ASSERT_TRUE_MESSAGE(condition(), message);
    }

    // Wie waitFor(), aber nur Linie und Gegenüber, ohne die gestellte Uhr weiterzudrehen - für Übergänge, die die
    // Wartezeit vor dem Neuaufbau nicht überspringen dürfen. Höchstens seconds echte Zeit.
    template <typename Condition> void waitWithoutTime(Condition condition, const char *message, int seconds = 3)
    {
        std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
        while (!condition() && std::chrono::steady_clock::now() - start < std::chrono::seconds(seconds))
        {
            _tcp->loop();
            _peer.poll();
        }
        TEST_ASSERT_TRUE_MESSAGE(condition(), message);
    }

    // Verbunden, und das Gegenüber hat die Verbindung angenommen.
    void connect(EmulatorChip &chip, size_t clients)
    {
        waitFor([&]() { return _tcp->state(chip) == Tcp::State::Connected && _peer._clients.size() >= clients; }, "verbinden");
    }

    Tcp::Counters counters(EmulatorChip &chip) const { return _tcp->counters(chip); }
};

std::unique_ptr<TcpRig> g_tcpRig;

TcpRig &startTcpRig(int receiveBuffer = 0)
{
    g_tcpRig.reset();
    g_tcpRig.reset(new TcpRig(receiveBuffer));
    return *g_tcpRig;
}

// Schreibt das Telegramm wie der Treiber (bis 64 Oktette): jedes Oktett mit seinem Positionsbyte, die Prüfsumme mit
// U_L_DataEnd.req.
void hostWriteTelegram(EmulatorChip &chip, const Bytes &telegram)
{
    for (size_t position = 0; position < telegram.size(); position++)
    {
        bool last = position + 1 == telegram.size();
        chip.hostWrite((uint8_t)((last ? 0x40 : 0x80) | (position & 0x3F)));
        chip.hostWrite(telegram[position]);
    }
}

// Liest alles, je Zugriff genau ein Byte.
Bytes hostRead(EmulatorChip &chip, size_t count = (size_t)-1)
{
    Bytes bytes;
    while (bytes.size() < count && chip.hostAvailable() > 0)
    {
        TEST_ASSERT_EQUAL_UINT32(1, chip.hostAvailable());
        bytes.push_back((uint8_t)chip.hostRead());
    }
    return bytes;
}

// Verbunden und mit Spannung, der Host hat das U_Reset.ind gelesen.
EmulatorChip &poweredChip(TcpRig &rig, const char *name = nullptr)
{
    EmulatorChip &chip = rig.chip(name);
    rig.connect(chip, rig._peer._clients.size() + 1);
    rig.waitFor([&]() { return chip.busVoltage(); }, "Busspannung");
    expectBytes({RESET_INDICATION}, hostRead(chip), "U_Reset.ind nach 03h 01h");
    return chip;
}

// ---------------------------------------------------------------------------------------------------
// G31 - Verbinden, 03h direkt danach, Hallo nur mit Namen
// ---------------------------------------------------------------------------------------------------

// G31 ohne Namen: kein Hallo, die Verbindung steht, die Busspannung bleibt aus, bis 03h 01h kommt - erst dann läuft der
// Chip hoch (U_Reset.ind).
void test_tcp_g31_connect_without_name()
{
    TcpRig &rig = startTcpRig();
    rig._peer._voltageOnAccept = -1;

    EmulatorChip &chip = rig.chip();
    TEST_ASSERT_FALSE_MESSAGE(chip.busVoltage(), "stromlos bis zur Verbindung");
    TEST_ASSERT_TRUE(rig._tcp->state(chip) == Tcp::State::Waiting);

    rig.connect(chip, 1);
    rig.steps(50);
    TEST_ASSERT_FALSE_MESSAGE(chip.busVoltage(), "verbunden, aber ohne 03h keine Spannung");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, chip.hostAvailable(), "stromlos: nichts zum Host");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, rig._peer._clients[0]._bytes, "ohne Namen kein Hallo");
    TEST_ASSERT_EQUAL_UINT32(1, rig.counters(chip)._connects);

    rig._peer.voltage(0, true);
    rig.waitFor([&]() { return chip.busVoltage(); }, "03h 01h schaltet die Spannung an");
    expectBytes({RESET_INDICATION}, hostRead(chip), "U_Reset.ind");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, rig._peer._clients[0]._bytes, "auch danach nichts hinaus");
}

// G31 mit Namen: das Hallo geht als allererste Nachricht hinaus, das erste Telegramm danach. Ein Name über 32 Byte wird
// beim Anhängen abgewiesen.
void test_tcp_g31_hello_with_name_goes_first()
{
    TcpRig &rig = startTcpRig();

    std::unique_ptr<EmulatorChip> tooLong(makeChip(NCN5130_KIND));
    TEST_ASSERT_FALSE_MESSAGE(rig._tcp->attach(*tooLong, "123456789012345678901234567890123"), "33 Byte Name");
    TEST_ASSERT_TRUE(rig._tcp->state(*tooLong) == Tcp::State::Detached);

    EmulatorChip &chip = poweredChip(rig, "e2-sensor");
    Bytes telegram = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true);
    hostWriteTelegram(chip, telegram);
    rig.waitFor([&]() { return rig._peer._clients[0]._messages.size() >= 2; }, "Hallo und Telegramm");

    const std::vector<PeerMessage> &received = rig._peer._clients[0]._messages;
    TEST_ASSERT_EQUAL_UINT32(2, received.size());
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(Tcp::MESSAGE_HELLO, received[0]._type, "Hallo zuerst");
    expectBytes(text("e2-sensor"), received[0]._payload, "Name im Hallo");
    TEST_ASSERT_EQUAL_HEX8(Tcp::MESSAGE_TELEGRAM, received[1]._type);
    expectBytes(telegram, received[1]._payload, "Telegramm nach dem Hallo");
}

// ---------------------------------------------------------------------------------------------------
// G32 - Telegramm herein, keine Quittung zurück
// ---------------------------------------------------------------------------------------------------

// G32: 01h von Virtual geht byteweise zum Host. Die Antwort des Emulators (hier ein ACK über U_Ackn.req im Fenster) geht
// nicht als 02h zurück - es geht gar nichts zurück -, sie wird gezählt.
void test_tcp_g32_telegram_in_without_acknowledge_back()
{
    TcpRig &rig = startTcpRig();
    EmulatorChip &chip = poweredChip(rig);

    Bytes telegram = standardTelegram(ADDRESS_TEST, ADDRESS_A, false, 2);
    rig._peer.send(0, message(Tcp::MESSAGE_TELEGRAM, telegram));
    rig.waitFor([&]() { return chip.hostAvailable() > 0; }, "Telegramm kommt an");
    TEST_ASSERT_EQUAL_UINT32(1, rig.counters(chip)._telegramsIn);

    Bytes head = hostRead(chip, telegram.size() - 1);
    chip.hostWrite(0x11); // U_Ackn.req, adressiert -> ACK
    Bytes all = concat({head, hostRead(chip)});
    expectBytes(telegram, all, "byteweise zum Host");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, rig.counters(chip)._acknowledgesDiscarded, "Antwort gezählt");

    rig.steps(200);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, rig._peer._clients[0]._bytes, "keine 02h, nichts zurück");
    TEST_ASSERT_EQUAL_UINT32(1, rig.counters(chip)._acknowledgesDiscarded);
}

// ---------------------------------------------------------------------------------------------------
// G33 - eigenes Telegramm, sofort positiv bestätigt
// ---------------------------------------------------------------------------------------------------

// G33: ein eigenes Telegramm geht als 01h hinaus; L_Data.con ist positiv, und zwar sofort - noch bevor loop() lief, ohne
// Antwort von Virtual. Das gilt für jedes Telegramm ("muss automatisch alles acken"), auch für einen Rahmen, den Virtual
// als ungültig verwirft (Länge passt nicht zum Kopf): einmal hinaus, positiv bestätigt, keine Wiederholung.
void test_tcp_g33_own_telegram_confirmed_at_once()
{
    TcpRig &rig = startTcpRig();
    EmulatorChip &chip = poweredChip(rig);

    Bytes telegram = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 2);
    hostWriteTelegram(chip, telegram);
    expectBytes(concat({telegram, {CON_POSITIVE}}), hostRead(chip), "Echo und L_Data.con, ohne loop()");
    TEST_ASSERT_EQUAL_UINT32(1, rig._tcp->counters(chip)._telegramsOut);

    rig.waitFor([&]() { return rig._peer.telegramsFrom(0).size() >= 1; }, "01h hinaus");
    expectBytes(telegram, rig._peer.telegramsFrom(0)[0], "Telegramm bei Virtual");

    Bytes broken = telegram;
    broken[5] = (uint8_t)((broken[5] & 0xF0) | 3); // Kopf sagt 3 Nutzoktette, es sind 2
    broken.back() = checksumOf(broken, broken.size() - 1);
    hostWriteTelegram(chip, broken);
    expectBytes(concat({broken, {CON_POSITIVE}}), hostRead(chip), "ungültiger Rahmen: ein Echo, positiv");
    TEST_ASSERT_EQUAL_UINT32(0, rig.counters(chip)._unconfirmed);
    TEST_ASSERT_EQUAL_UINT32(2, rig.counters(chip)._telegramsOut);
    rig.waitFor([&]() { return rig._peer.telegramsFrom(0).size() >= 2; }, "ungültiger Rahmen hinaus");
    rig.steps(50);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, rig._peer.telegramsFrom(0).size(), "genau einmal");
    expectBytes(broken, rig._peer.telegramsFrom(0)[1], "unverändert bei Virtual");
}

// ---------------------------------------------------------------------------------------------------
// Linie frei
// ---------------------------------------------------------------------------------------------------

// Nach einem fremden Telegramm gilt die Linie für den Chip als belegt, bis Bus::Tcp ihm "Linie frei" (FFh) gibt - das
// geschieht in loop(), sobald er geantwortet hat. Ein eigenes Telegramm, das im Fenster geschrieben wurde, wartet so lange
// und geht dann sofort bestätigt hinaus. Ein zweites Telegramm von Virtual, das im selben Stück kam, wird erst nach der
// Antwort auf das erste zugestellt.
void test_tcp_line_free_after_answer()
{
    TcpRig &rig = startTcpRig();
    EmulatorChip &chip = poweredChip(rig);

    Bytes first = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 1, 0xBC, 1);
    Bytes second = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 1, 0xBC, 2);
    rig._peer.send(0, concat({message(Tcp::MESSAGE_TELEGRAM, first), message(Tcp::MESSAGE_TELEGRAM, second)}));
    rig.waitFor([&]() { return chip.hostAvailable() > 0; }, "erstes Telegramm");
    rig.steps(20);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, rig.counters(chip)._telegramsIn, "das zweite wartet auf die Antwort");

    Bytes own = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 1, 0xBC, 3);
    Bytes head = hostRead(chip, first.size() - 1);
    hostWriteTelegram(chip, own);
    uint16_t pendingLength = 0;
    TEST_ASSERT_NOT_NULL_MESSAGE(chip.pendingTelegram(pendingLength), "eigenes wartet auf die freie Linie");

    expectBytes(first, concat({head, hostRead(chip)}), "erstes Telegramm");
    TEST_ASSERT_NOT_NULL_MESSAGE(chip.pendingTelegram(pendingLength), "ohne loop() kein Linie frei");
    TEST_ASSERT_EQUAL_UINT32(1, rig.counters(chip)._acknowledgesDiscarded);

    rig.step();
    TEST_ASSERT_NULL_MESSAGE(chip.pendingTelegram(pendingLength), "Linie frei: eigenes ging hinaus");
    expectBytes(concat({own, {CON_POSITIVE}, second}), hostRead(chip), "Echo, L_Data.con, dann das zweite");
    TEST_ASSERT_EQUAL_UINT32(2, rig.counters(chip)._telegramsIn);
    rig.waitFor([&]() { return rig._peer.telegramsFrom(0).size() >= 1; }, "eigenes bei Virtual");
    expectBytes(own, rig._peer.telegramsFrom(0)[0], "eigenes bei Virtual");
}

// ---------------------------------------------------------------------------------------------------
// G34 - Müll, Stücke, mehrere Nachrichten in einem Stück
// ---------------------------------------------------------------------------------------------------

// G34: in einem Stück sieben Nachrichten, die ignoriert und gezählt werden (Länge 0, überlang samt Inhalt, 01h ohne
// Nutzdaten, 03h mit zwei Bytes, 03h mit 02h, Hallo von der Linie, unbekannter Typ), dahinter ein gültiges Telegramm;
// danach ein Telegramm Byte für Byte. Beide kommen unversehrt an, die Spannung bleibt an.
void test_tcp_g34_junk_fragments_and_batches()
{
    TcpRig &rig = startTcpRig();
    EmulatorChip &chip = poweredChip(rig);

    Bytes overlong = {0x01, 0x2C, Tcp::MESSAGE_TELEGRAM}; // Länge 300
    for (int i = 0; i < 299; i++)
        overlong.push_back((uint8_t)(0x01 + i)); // sähe sonst wie Nachrichten aus
    Bytes first = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 1, 0xBC, 1);
    Bytes batch = concat({{0x00, 0x00},
                          overlong,
                          message(Tcp::MESSAGE_TELEGRAM),
                          message(Tcp::MESSAGE_BUS_VOLTAGE, {0x01, 0x01}),
                          message(Tcp::MESSAGE_BUS_VOLTAGE, {0x02}),
                          message(Tcp::MESSAGE_HELLO, text("x")),
                          message(0x07, {0xAA}),
                          message(Tcp::MESSAGE_TELEGRAM, first)});
    rig._peer.send(0, batch);
    rig.waitFor([&]() { return chip.hostAvailable() > 0; }, "Telegramm hinter dem Müll");
    TEST_ASSERT_EQUAL_UINT32(7, rig.counters(chip)._ignored);
    expectBytes(first, hostRead(chip), "erstes Telegramm unversehrt");
    TEST_ASSERT_TRUE_MESSAGE(chip.busVoltage(), "Spannung bleibt");

    Bytes second = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 3, 0xBC, 2);
    Bytes pieces = message(Tcp::MESSAGE_TELEGRAM, second);
    for (uint8_t value : pieces)
    {
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, chip.hostAvailable(), "erst mit dem letzten Stück");
        rig._peer.send(0, {value});
        rig.steps(3);
    }
    rig.waitFor([&]() { return chip.hostAvailable() > 0; }, "Telegramm aus Stücken");
    expectBytes(second, hostRead(chip), "zweites Telegramm unversehrt");
    TEST_ASSERT_EQUAL_UINT32(2, rig.counters(chip)._telegramsIn);
    TEST_ASSERT_EQUAL_UINT32(7, rig.counters(chip)._ignored);
}

// ---------------------------------------------------------------------------------------------------
// G35 - Busspannung, Abbruch, Neuaufbau, abgeklemmt
// ---------------------------------------------------------------------------------------------------

// G35: 03h schaltet aus und an. Schließt Virtual die Verbindung, ist der Chip stromlos; vor Ablauf der Wartezeit kein
// neuer Versuch, danach Neuaufbau mit erneutem Hallo, und die Spannung bleibt aus bis zum nächsten 03h. Ein Gerät, das
// in Virtual abgeklemmt ist (03h 00h nach dem Aufbau), bleibt stromlos und still.
void test_tcp_g35_voltage_loss_and_reconnect()
{
    TcpRig &rig = startTcpRig();
    EmulatorChip &chip = poweredChip(rig, "dev");

    rig._peer.voltage(0, false);
    rig.waitFor([&]() { return !chip.busVoltage(); }, "03h 00h");
    rig._peer.voltage(0, true);
    rig.waitFor([&]() { return chip.busVoltage(); }, "03h 01h");
    expectBytes({RESET_INDICATION}, hostRead(chip), "U_Reset.ind nach der Rückkehr");

    rig._peer._voltageOnAccept = -1;
    rig._peer.closeClient(0);
    rig.waitFor([&]() { return rig._tcp->state(chip) == Tcp::State::Waiting; }, "Abbruch erkannt");
    TEST_ASSERT_FALSE_MESSAGE(chip.busVoltage(), "Abbruch = aus");

    rig.steps(200); // 10 ms gestellte Zeit
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, rig._peer._clients.size(), "kein Versuch vor der Wartezeit");

    tpuartNativeClockUs() += TPUART_EMULATOR_TCP_RECONNECT_MS * 1000;
    rig.connect(chip, 2);
    rig.waitFor([&]() { return !rig._peer._clients[1]._messages.empty(); }, "Hallo nach dem Neuaufbau");
    TEST_ASSERT_EQUAL_HEX8(Tcp::MESSAGE_HELLO, rig._peer._clients[1]._messages[0]._type);
    expectBytes(text("dev"), rig._peer._clients[1]._messages[0]._payload, "Name");
    rig.steps(50);
    TEST_ASSERT_FALSE_MESSAGE(chip.busVoltage(), "aus bis zum nächsten 03h");
    TEST_ASSERT_EQUAL_UINT32(2, rig.counters(chip)._connects);

    rig._peer.voltage(1, true);
    rig.waitFor([&]() { return chip.busVoltage(); }, "03h 01h nach dem Neuaufbau");
    expectBytes({RESET_INDICATION}, hostRead(chip), "U_Reset.ind");

    // Abgeklemmt: Virtual meldet nach dem Aufbau 03h 00h.
    rig._peer._voltageOnAccept = 0;
    rig._peer.closeClient(1);
    rig.waitFor([&]() { return rig._tcp->state(chip) == Tcp::State::Waiting; }, "zweiter Abbruch");
    tpuartNativeClockUs() += TPUART_EMULATOR_TCP_RECONNECT_MS * 1000;
    rig.connect(chip, 3);
    rig.steps(100);
    TEST_ASSERT_FALSE_MESSAGE(chip.busVoltage(), "abgeklemmt: stromlos");
    chip.hostWrite(0x02); // U_State.req
    rig.steps(20);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, chip.hostAvailable(), "abgeklemmt: still");
}

// ---------------------------------------------------------------------------------------------------
// G36 - 02h wird ignoriert
// ---------------------------------------------------------------------------------------------------

// G36: ein 02h von Virtual wird ignoriert und gezählt - es erreicht den Chip nicht (im Busmonitor ginge eine Quittung
// sonst als Byte zum Host), und es zählt nicht als sonstiger Müll.
void test_tcp_g36_acknowledge_message_ignored()
{
    TcpRig &rig = startTcpRig();
    EmulatorChip &chip = poweredChip(rig);
    chip.hostWrite(0x05); // U_Busmon.req
    TEST_ASSERT_TRUE(chip.busMonitor());

    rig._peer.send(0, message(Tcp::MESSAGE_ACKNOWLEDGE, {0xCC}));
    rig.waitFor([&]() { return rig.counters(chip)._acknowledgesIgnored >= 1; }, "02h gezählt");
    rig.steps(20);
    TEST_ASSERT_EQUAL_UINT32(1, rig.counters(chip)._acknowledgesIgnored);
    TEST_ASSERT_EQUAL_UINT32(0, rig.counters(chip)._ignored);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, chip.hostAvailable(), "nichts zum Host");
}

// ---------------------------------------------------------------------------------------------------
// Gescheiterter Verbindungsaufbau
// ---------------------------------------------------------------------------------------------------

// Lauscht niemand auf dem Port, scheitert der Aufbau (abgewiesen, über poll()/SO_ERROR erkannt). Bis zur Wartezeit gibt es
// keinen neuen Versuch, auch wenn inzwischen wieder jemand lauscht; danach gelingt er, und 03h schaltet die Spannung an.
// NUR POSIX: unter Windows dauert ein abgewiesener Aufbau auf Loopback rund 2 s (das System wiederholt das SYN nach dem
// RST), das passt nicht zu den schnellen Fällen.
void test_tcp_failed_connect_retries_after_wait()
{
    #ifdef _WIN32
    TEST_IGNORE_MESSAGE("nur POSIX: ein abgewiesener Aufbau auf Loopback dauert unter Windows rund 2 s");
    #else
    TcpRig &rig = startTcpRig();
    uint16_t port = rig._peer._port;
    rig._peer.stopListening();

    EmulatorChip &chip = rig.chip();
    rig._tcp->loop(); // erster Versuch
    rig.waitWithoutTime([&]() { return rig._tcp->state(chip) == Tcp::State::Waiting; }, "Aufbau gescheitert");
    TEST_ASSERT_EQUAL_UINT32(0, rig.counters(chip)._connects);
    TEST_ASSERT_FALSE(chip.busVoltage());

    rig._peer.startListening(port);
    rig.steps(200); // 10 ms gestellte Zeit, weit unter der Wartezeit
    TEST_ASSERT_TRUE_MESSAGE(rig._tcp->state(chip) == Tcp::State::Waiting, "kein Versuch vor der Wartezeit");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, rig._peer._clients.size(), "kein Versuch vor der Wartezeit");

    tpuartNativeClockUs() += TPUART_EMULATOR_TCP_RECONNECT_MS * 1000;
    rig.connect(chip, 1);
    rig.waitFor([&]() { return chip.busVoltage(); }, "Spannung nach dem Neuversuch");
    TEST_ASSERT_EQUAL_UINT32(1, rig.counters(chip)._connects);
    #endif
}

// ---------------------------------------------------------------------------------------------------
// Teilsendungen
// ---------------------------------------------------------------------------------------------------

// Liest das Gegenüber nicht, nimmt der Socket irgendwann nichts mehr: was er nicht nahm, bleibt im festen Sendepuffer und
// geht später hinaus; ist auch der voll, bekommt ein Telegramm FFh statt CCh. Liest das Gegenüber wieder, kommt jedes
// angenommene Telegramm genau einmal und unversehrt an.
//
// Damit das nicht an der Größe der Systempuffer hängt: das Gegenüber nimmt mit kleinem SO_RCVBUF an (das kleine
// Empfangsfenster bremst auch den Sendepuffer von Bus::Tcp), und gesendet wird, bis der beobachtbare Zustand eintritt -
// die Grenze (eine Million Telegramme, rund 266 MB) ist nur ein Schutz gegen Endlosschleifen, kein erwarteter Wert.
void test_tcp_partial_sends_are_buffered()
{
    TcpRig &rig = startTcpRig(4096);
    EmulatorChip &chip = poweredChip(rig);
    rig._peer._reading = false;

    Bytes telegram = extendedTelegram(ADDRESS_A, 254); // 263 Oktette
    bool sawBacklog = false;
    for (uint32_t i = 0; i < 1000000 && rig.counters(chip)._unconfirmed == 0; i++)
    {
        telegram[7] = (uint8_t)i; // Laufnummer in den ersten Oktetten hinter der Länge
        telegram[8] = (uint8_t)(i >> 8);
        telegram[9] = (uint8_t)(i >> 16);
        telegram.back() = checksumOf(telegram, telegram.size() - 1);
        rig._tcp->telegram(chip, telegram.data(), (uint16_t)telegram.size());
        rig._tcp->loop();
        if (rig._tcp->queued(chip) > 0) sawBacklog = true;
    }
    TEST_ASSERT_TRUE_MESSAGE(rig.counters(chip)._unconfirmed > 0, "Sendepuffer läuft voll");
    TEST_ASSERT_TRUE_MESSAGE(sawBacklog, "Teilsendung bleibt im Puffer");

    uint32_t sent = rig.counters(chip)._telegramsOut;
    rig._peer._reading = true;
    rig.waitFor([&]() { return rig._peer.telegramsFrom(0).size() >= sent; }, "alles kommt an", 200000);
    std::vector<Bytes> received = rig._peer.telegramsFrom(0);
    TEST_ASSERT_EQUAL_UINT32(sent, received.size());
    for (uint32_t i = 0; i < sent; i++)
    {
        TEST_ASSERT_EQUAL_UINT32(telegram.size(), received[i].size());
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(i, (uint32_t)(received[i][7] | (received[i][8] << 8) | (received[i][9] << 16)),
                                         "Reihenfolge");
        TEST_ASSERT_EQUAL_HEX8(checksumOf(received[i], received[i].size() - 1), received[i].back());
    }
    TEST_ASSERT_EQUAL_UINT32(0, rig._tcp->queued(chip));
}

// ---------------------------------------------------------------------------------------------------
// Mehrere Emulatoren an einem Bus::Tcp, mit Treibern
// ---------------------------------------------------------------------------------------------------

// Zwei Geräte (Treiber + NCN5130) an einem Bus::Tcp, jedes mit eigener Verbindung; das Gegenüber verteilt wie Virtual an
// alle außer dem Absender. Ein Gruppentelegramm von A kommt bei B an und nicht als fremdes bei A, und A sieht sofort ein
// positives L_Data.con; ebenso umgekehrt. Bricht die Verbindung von A ab, ist nur A stromlos.
void test_tcp_two_emulators_with_drivers()
{
    TcpRig &rig = startTcpRig();
    Node &a = rig.node(ADDRESS_A, "a");
    Node &b = rig.node(ADDRESS_B, "b");
    b._group = GROUP_ADDRESS;
    a._group = GROUP_ADDRESS;

    rig.waitFor([&]() { return a._chip->busVoltage() && b._chip->busVoltage(); }, "beide mit Spannung");
    TEST_ASSERT_EQUAL_UINT32(2, rig._peer._clients.size());
    a._dll.begin(BcuType::Ncn5120);
    b._dll.begin(BcuType::Ncn5120);
    rig.waitFor(
        [&]() {
            return a._dll.isConnected() && b._dll.isConnected() && a._chip->ownAddress() == ADDRESS_A &&
                   b._chip->ownAddress() == ADDRESS_B;
        },
        "Treiber verbunden", 12000);

    Bytes fromA = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 1, 0xBC, 1);
    TEST_ASSERT_TRUE(a.send(fromA));
    rig.waitFor([&]() { return a.confirmations() == 1 && b.foreign().size() == 1; }, "A -> B");
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, a.lastConfirmation(), "A positiv bestätigt");
    expectFrame(b.foreign()[0], fromA, "bei B");
    rig.steps(100);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, a.foreign().size(), "nicht bei A");

    Bytes fromB = standardTelegram(ADDRESS_B, GROUP_ADDRESS, true, 1, 0xBC, 2);
    TEST_ASSERT_TRUE(b.send(fromB));
    rig.waitFor([&]() { return b.confirmations() == 1 && a.foreign().size() == 1; }, "B -> A");
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, b.lastConfirmation(), "B positiv bestätigt");
    expectFrame(a.foreign()[0], fromB, "bei A");
    rig.steps(100);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, b.foreign().size(), "nicht bei B");
    TEST_ASSERT_EQUAL_UINT32(1, rig.counters(*a._chip)._telegramsOut);
    TEST_ASSERT_EQUAL_UINT32(1, rig.counters(*b._chip)._telegramsOut);
    expectNoErrors(a);
    expectNoErrors(b);

    rig._peer.closeClient(rig._peer.clientNamed("a"));
    rig.waitFor([&]() { return rig._tcp->state(*a._chip) == Tcp::State::Waiting; }, "A abgebrochen");
    TEST_ASSERT_FALSE_MESSAGE(a._chip->busVoltage(), "A stromlos");
    TEST_ASSERT_TRUE_MESSAGE(b._chip->busVoltage(), "B behält Spannung");
    TEST_ASSERT_TRUE(rig._tcp->state(*b._chip) == Tcp::State::Connected);
}

// ---------------------------------------------------------------------------------------------------
// Durchstich gegen das echte Virtual, nur auf Anforderung
// ---------------------------------------------------------------------------------------------------

// Adressen, die auf der Linie 1.1 von Virtual sonst niemand benutzt.
constexpr uint16_t VIRTUAL_ADDRESS_A = 0x11C9;    // 1.1.201
constexpr uint16_t VIRTUAL_ADDRESS_B = 0x11CA;    // 1.1.202
constexpr uint16_t VIRTUAL_GROUP_A_TO_B = 0x3F07; // 7/7/7
constexpr uint16_t VIRTUAL_GROUP_B_TO_A = 0x3F06; // 7/7/6

// Obergrenzen in echter Zeit: Verbindungsaufbau beider Treiber, ein Telegramm hin samt Bestätigung, und wie lange nach
// dem Ankommen noch auf eine Doppelung gewartet wird.
constexpr int VIRTUAL_CONNECT_MS = 6000;
constexpr int VIRTUAL_TELEGRAM_MS = 2000;
constexpr int VIRTUAL_SETTLE_MS = 300;

// GroupValueWrite mit einem Wert von höchstens 6 Bit: Standardtelegramm, Priorität niedrig, nicht wiederholt.
Bytes groupValueWrite(uint16_t source, uint16_t group, uint8_t value)
{
    Bytes data = {0xBC, (uint8_t)(source >> 8), (uint8_t)source, (uint8_t)(group >> 8), (uint8_t)group, 0xE1, 0x00,
                  (uint8_t)(0x80 | (value & 0x3F))};
    data.push_back(checksumOf(data, data.size()));
    return data;
}

// Wie oft ein gültiges Telegramm von source an destination als fremdes (ohne TX-Flag) beim Treiber ankam. Eine
// Wiederholung zählt mit - es soll genau eines ankommen.
size_t foreignFrom(const Node &node, uint16_t source, uint16_t destination)
{
    size_t count = 0;
    for (const ReceivedFrame &frame : node.foreign())
    {
        size_t offset = (frame._data.size() > 0 && (frame._data[0] & 0x80)) ? 1 : 2; // Standard- oder erweiterter Rahmen
        if (!frame._valid || frame._data.size() < offset + 4) continue;
        uint16_t from = (uint16_t)((frame._data[offset] << 8) | frame._data[offset + 1]);
        uint16_t to = (uint16_t)((frame._data[offset + 2] << 8) | frame._data[offset + 3]);
        if (from == source && to == destination) count++;
    }
    return count;
}

std::string hexOf(const Bytes &data)
{
    std::string hex;
    for (uint8_t byte : data)
    {
        char digits[4];
        snprintf(digits, sizeof(digits), " %02X", byte);
        hex += digits;
    }
    return hex;
}

// Zwei Geräte an einem Bus::Tcp gegen das echte Virtual: A (Treiber + NCN5130) und B (Treiber + TPUART2), jedes mit
// eigener Verbindung. Die gestellte Uhr läuft mit der echten Zeit mit, jeder Treiber wird mit begin() gestartet, sobald
// sein Chip Spannung hat (03h 01h). Reihenfolge der Member ist Absicht: die Tcp wird zuerst zerstört und hängt die Chips
// ab, solange sie noch leben.
struct VirtualRig
{
    using Clock = std::chrono::steady_clock;

    Node _a;
    Node _b;
    Tcp _tcp;
    bool _begunA = false;
    bool _begunB = false;
    uint32_t _steps = 0;
    Clock::time_point _last;

    VirtualRig(uint16_t port, const char *host)
        : _a(NCN5130_KIND), _b(TPUART2_KIND), _tcp(port, host), _last(Clock::now())
    {
    }

    void drive(Node &node, bool &begun)
    {
        node._dll.tick();
        node._dll.loop();
        if (!begun && node._chip->busVoltage())
        {
            node._dll.begin(node._kind._type);
            begun = true;
        }
    }

    // Ein Schritt ohne Schlaf: unter Windows schläft sleep_for() auch für 200 µs oft eine ganze Zeitscheibe.
    void step()
    {
        Clock::time_point now = Clock::now();
        tpuartNativeClockUs() += (uint32_t)std::chrono::duration_cast<std::chrono::microseconds>(now - _last).count();
        _last = now;
        drive(_a, _begunA);
        drive(_b, _begunB);
        _tcp.loop();
        _steps++;
        std::this_thread::yield();
    }

    // Läuft, bis die Bedingung gilt, höchstens milliseconds echte Zeit; gibt die Bedingung zurück.
    template <typename Condition> bool runUntil(Condition condition, int milliseconds)
    {
        Clock::time_point start = Clock::now();
        while (!condition())
        {
            if (Clock::now() - start > std::chrono::milliseconds(milliseconds)) return condition();
            step();
        }
        return true;
    }

    void runFor(int milliseconds)
    {
        runUntil([]() { return false; }, milliseconds);
    }

    bool connected(Node &node, uint16_t address) const { return node._dll.isConnected() && node._chip->ownAddress() == address; }
};

std::unique_ptr<VirtualRig> g_virtualRig;

// Berichtet je Gerät die Zähler von Bus::Tcp und jedes Telegramm, das beim Treiber ankam (TX = eigenes mit L_Data.con).
void reportVirtual(VirtualRig &rig, const char *label, Node &node)
{
    Tcp::Counters counters = rig._tcp.counters(*node._chip);
    char line[240];
    snprintf(line, sizeof(line),
             "%s (%s): state %d, Spannung %d, Treiber verbunden %d, connects %u, 01h herein %u, 01h hinaus %u, unbestaetigt %u, "
             "Antworten verworfen %u, 02h %u, ignoriert %u, Fehler %u",
             label, node._kind._name, (int)rig._tcp.state(*node._chip), node._chip->busVoltage() ? 1 : 0,
             node._dll.isConnected() ? 1 : 0, (unsigned)counters._connects, (unsigned)counters._telegramsIn,
             (unsigned)counters._telegramsOut, (unsigned)counters._unconfirmed, (unsigned)counters._acknowledgesDiscarded,
             (unsigned)counters._acknowledgesIgnored, (unsigned)counters._ignored, (unsigned)node._errors.size());
    TEST_MESSAGE(line);
    for (const ReceivedFrame &frame : node._frames)
    {
        std::string text = std::string(label) + ((frame._flags & TP_FRAME_FLAG_TX) ? " TX:" : (frame._valid ? " RX:" : " ungueltig:"));
        text += hexOf(frame._data);
        TEST_MESSAGE(text.c_str());
    }
    for (const std::string &error : node._errors)
    {
        std::string text = std::string(label) + " Fehler: " + error;
        TEST_MESSAGE(text.c_str());
    }
}

// Läuft nur mit TPUART_EMULATOR_VIRTUAL=host:port[:name] (IPv4), sonst übersprungen. Zwei Geräte hängen sich an den
// externen Zugang der Linie (Hallo "name-A" und "name-B", ohne Namen keines): A = Treiber + NCN5130 als 1.1.201,
// B = Treiber + TPUART2 als 1.1.202. Sind beide Treiber verbunden, schickt A über pushTransmitQueue() ein GroupValueWrite
// 1 an 7/7/7: A bekommt ein positives L_Data.con, B empfängt es genau einmal, A nicht als fremdes. Dann umgekehrt B an
// 7/7/6. Der aktive Teil hängt nicht am Verkehr der Geräte in Virtual; danach wird bis TPUART_EMULATOR_VIRTUAL_SECONDS
// (Vorgabe 7, ab dem Start gezählt) weiter mitgehört und am Ende alles berichtet.
void test_tcp_against_virtual()
{
    const char *setting = getenv("TPUART_EMULATOR_VIRTUAL");
    if (setting == nullptr || setting[0] == '\0') TEST_IGNORE_MESSAGE("TPUART_EMULATOR_VIRTUAL=host:port[:name] nicht gesetzt");

    std::string value(setting);
    size_t colon = value.find(':');
    TEST_ASSERT_TRUE_MESSAGE(colon != std::string::npos, "Format host:port[:name]");
    std::string host = value.substr(0, colon);
    std::string rest = value.substr(colon + 1);
    size_t second = rest.find(':');
    uint16_t port = (uint16_t)atoi(rest.substr(0, second).c_str());
    std::string name = second == std::string::npos ? std::string() : rest.substr(second + 1);
    if (name.size() > Tcp::NAME_LENGTH_MAX - 2) name.resize(Tcp::NAME_LENGTH_MAX - 2); // Platz für "-A"/"-B"
    std::string nameA = name.empty() ? std::string() : name + "-A";
    std::string nameB = name.empty() ? std::string() : name + "-B";
    const char *secondsSetting = getenv("TPUART_EMULATOR_VIRTUAL_SECONDS");
    int seconds = secondsSetting != nullptr && atoi(secondsSetting) > 0 ? atoi(secondsSetting) : 7;

    std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
    Timer::instance().setInterval(0);
    g_virtualRig.reset();
    g_virtualRig.reset(new VirtualRig(port, host.c_str()));
    VirtualRig &rig = *g_virtualRig;
    Node &a = rig._a;
    Node &b = rig._b;
    a._dll.setOwnAddress(VIRTUAL_ADDRESS_A);
    b._dll.setOwnAddress(VIRTUAL_ADDRESS_B);
    a._group = VIRTUAL_GROUP_B_TO_A;
    b._group = VIRTUAL_GROUP_A_TO_B;
    TEST_ASSERT_TRUE(rig._tcp.attach(*a._chip, nameA.empty() ? nullptr : nameA.c_str()));
    TEST_ASSERT_TRUE(rig._tcp.attach(*b._chip, nameB.empty() ? nullptr : nameB.c_str()));

    // Aufbau: beide Treiber verbunden, die eigenen Adressen im Chip.
    bool connected = rig.runUntil([&]() { return rig.connected(a, VIRTUAL_ADDRESS_A) && rig.connected(b, VIRTUAL_ADDRESS_B); },
                                  VIRTUAL_CONNECT_MS);

    // A -> B über die normale Sendeschnittstelle des Treibers.
    bool sentA = false;
    bool arrivedAtB = false;
    size_t confirmationsA = 0, atB = 0, echoAtA = 0;
    uint8_t confirmationA = 0;
    Bytes fromA = groupValueWrite(VIRTUAL_ADDRESS_A, VIRTUAL_GROUP_A_TO_B, 1);
    if (connected)
    {
        sentA = a.send(fromA);
        arrivedAtB = rig.runUntil(
            [&]() { return a.confirmations() >= 1 && foreignFrom(b, VIRTUAL_ADDRESS_A, VIRTUAL_GROUP_A_TO_B) >= 1; },
            VIRTUAL_TELEGRAM_MS);
        rig.runFor(VIRTUAL_SETTLE_MS); // eine Doppelung oder ein Echo hätte jetzt Zeit
        confirmationsA = a.confirmations();
        confirmationA = a.lastConfirmation();
        atB = foreignFrom(b, VIRTUAL_ADDRESS_A, VIRTUAL_GROUP_A_TO_B);
        echoAtA = foreignFrom(a, VIRTUAL_ADDRESS_A, VIRTUAL_GROUP_A_TO_B);
    }

    // B -> A.
    bool sentB = false;
    bool arrivedAtA = false;
    size_t confirmationsB = 0, atA = 0, echoAtB = 0;
    uint8_t confirmationB = 0;
    Bytes fromB = groupValueWrite(VIRTUAL_ADDRESS_B, VIRTUAL_GROUP_B_TO_A, 1);
    if (arrivedAtB)
    {
        sentB = b.send(fromB);
        arrivedAtA = rig.runUntil(
            [&]() { return b.confirmations() >= 1 && foreignFrom(a, VIRTUAL_ADDRESS_B, VIRTUAL_GROUP_B_TO_A) >= 1; },
            VIRTUAL_TELEGRAM_MS);
        rig.runFor(VIRTUAL_SETTLE_MS);
        confirmationsB = b.confirmations();
        confirmationB = b.lastConfirmation();
        atA = foreignFrom(a, VIRTUAL_ADDRESS_B, VIRTUAL_GROUP_B_TO_A);
        echoAtB = foreignFrom(b, VIRTUAL_ADDRESS_B, VIRTUAL_GROUP_B_TO_A);
    }

    // Passiver Teil: weiter mithören bis zur gewünschten Laufzeit.
    int elapsed = (int)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
    if (elapsed < seconds * 1000) rig.runFor(seconds * 1000 - elapsed);

    char line[260];
    snprintf(line, sizeof(line),
             "Virtual %s:%u, %d s, %u Schritte: verbunden %d; A->B gesendet %d, L_Data.con %u (Flags %02X), bei B %u, bei A %u; "
             "B->A gesendet %d, L_Data.con %u (Flags %02X), bei A %u, bei B %u",
             host.c_str(), (unsigned)port, seconds, (unsigned)rig._steps, connected ? 1 : 0, sentA ? 1 : 0,
             (unsigned)confirmationsA, confirmationA, (unsigned)atB, (unsigned)echoAtA, sentB ? 1 : 0, (unsigned)confirmationsB,
             confirmationB, (unsigned)atA, (unsigned)echoAtB);
    TEST_MESSAGE(line);
    std::string sent = "A sendet:" + hexOf(fromA) + " / B sendet:" + hexOf(fromB);
    TEST_MESSAGE(sent.c_str());
    reportVirtual(rig, "A", a);
    reportVirtual(rig, "B", b);

    TEST_ASSERT_TRUE_MESSAGE(rig._tcp.counters(*a._chip)._connects >= 1 && rig._tcp.counters(*b._chip)._connects >= 1,
                             "keine Verbindung zu Virtual");
    TEST_ASSERT_TRUE_MESSAGE(rig._begunA && rig._begunB, "keine Busspannung (03h 01h) von Virtual");
    TEST_ASSERT_TRUE_MESSAGE(connected, "Treiber nicht verbunden");
    TEST_ASSERT_TRUE_MESSAGE(sentA, "A: pushTransmitQueue");
    TEST_ASSERT_TRUE_MESSAGE(arrivedAtB, "A -> B: Bestätigung oder Empfang fehlt");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, confirmationsA, "A: genau ein L_Data.con");
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, confirmationA, "A: positiv bestätigt");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, atB, "B empfängt das Telegramm von A genau einmal");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, echoAtA, "A bekommt sein Telegramm nicht als fremdes zurück");
    TEST_ASSERT_TRUE_MESSAGE(sentB, "B: pushTransmitQueue");
    TEST_ASSERT_TRUE_MESSAGE(arrivedAtA, "B -> A: Bestätigung oder Empfang fehlt");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, confirmationsB, "B: genau ein L_Data.con");
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, confirmationB, "B: positiv bestätigt");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, atA, "A empfängt das Telegramm von B genau einmal");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, echoAtB, "B bekommt sein Telegramm nicht als fremdes zurück");
    TEST_ASSERT_EQUAL_UINT32(1, rig._tcp.counters(*a._chip)._telegramsOut);
    TEST_ASSERT_EQUAL_UINT32(1, rig._tcp.counters(*b._chip)._telegramsOut);
    expectNoErrors(a);
    expectNoErrors(b);

    g_virtualRig.reset(); // die Tcp hängt die Chips ab, bevor die Geräte gehen
}

} // namespace

void releaseEmulatorTcpRig()
{
    g_tcpRig.reset();
    g_virtualRig.reset(); // der Durchstich gegen Virtual (test_tcp_against_virtual)
}

void runEmulatorTcpTests()
{
    RUN_TEST(test_tcp_g31_connect_without_name);
    RUN_TEST(test_tcp_g31_hello_with_name_goes_first);
    RUN_TEST(test_tcp_g32_telegram_in_without_acknowledge_back);
    RUN_TEST(test_tcp_g33_own_telegram_confirmed_at_once);
    RUN_TEST(test_tcp_line_free_after_answer);
    RUN_TEST(test_tcp_g34_junk_fragments_and_batches);
    RUN_TEST(test_tcp_g35_voltage_loss_and_reconnect);
    RUN_TEST(test_tcp_g36_acknowledge_message_ignored);
    RUN_TEST(test_tcp_failed_connect_retries_after_wait);
    RUN_TEST(test_tcp_partial_sends_are_buffered);
    RUN_TEST(test_tcp_two_emulators_with_drivers);
    RUN_TEST(test_tcp_against_virtual);
}

#else // Hardware: Bus::Tcp gibt es nur auf dem Host

void releaseEmulatorTcpRig() {}

void runEmulatorTcpTests() {}

#endif
