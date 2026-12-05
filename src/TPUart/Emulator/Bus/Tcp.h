#pragma once
#ifndef TPUART_EMULATOR
    #error "TPUart-Emulator: nur mit -D TPUART_EMULATOR (Testbau)"
#endif
#include <stddef.h>
#include <stdint.h>

#include "TPUart/Emulator/Bus/Abstract.h"
#include "TPUart/Types.h"

// NUR AUF DEM HOST. Bus::Tcp spricht Windows- bzw. POSIX-Sockets und gibt es deshalb nur dort; auf den Zielplattformen
// (ARDUINO_ARCH_RP2040, ARDUINO_ARCH_ESP32, ESP-IDF) bleibt diese Datei leer, die Library übersetzt dort unverändert.
// Von außen vorzugeben, wenn die Erkennung für einen Host nicht passt (1 = da, 0 = nicht da).
#ifndef TPUART_EMULATOR_TCP
    #if defined(TPUART_EMULATOR) && !defined(ARDUINO_ARCH_RP2040) && !defined(ARDUINO_ARCH_ESP32) && !defined(ESP_PLATFORM) &&                    \
        (defined(_WIN32) || defined(__unix__) || defined(__APPLE__))
        #define TPUART_EMULATOR_TCP 1
    #else
        #define TPUART_EMULATOR_TCP 0
    #endif
#endif

#if TPUART_EMULATOR_TCP

// Plätze - so viele Emulatoren lassen sich anhängen, jeder mit eigener Verbindung. Derselbe Schalter wie bei
// Bus::Local (dort mindestens drei).
#ifndef TPUART_EMULATOR_BUS_SLOTS
    #define TPUART_EMULATOR_BUS_SLOTS 4
#endif

// Wartezeit vor dem nächsten Verbindungsversuch nach einem Abbruch oder Fehlschlag, in Millisekunden. Das ist die
// einzige Stelle im Emulator mit einer Uhr (millis()).
#ifndef TPUART_EMULATOR_TCP_RECONNECT_MS
    #define TPUART_EMULATOR_TCP_RECONNECT_MS 1000
#endif

// Empfangspuffer je Verbindung in Bytes; fasst mindestens eine längste Nachricht (2 + 1 + 263).
#ifndef TPUART_EMULATOR_TCP_RX_BUFFER
    #define TPUART_EMULATOR_TCP_RX_BUFFER 1024
#endif

// Sendepuffer je Verbindung in Bytes; fasst mindestens das Hallo und eine längste Nachricht.
#ifndef TPUART_EMULATOR_TCP_TX_BUFFER
    #define TPUART_EMULATOR_TCP_TX_BUFFER 2048
#endif

namespace TPUart
{
namespace Emulator
{
namespace Bus
{

// TP-LINIE VON OPENKNX VIRTUAL ÜBER TCP (Issue #92, docs/agents/Emulator.md, "Bus::Tcp"). Jeder angehängte Emulator
// bekommt seine EIGENE Verbindung zum externen Zugang einer Linie in Virtual und ist dort ein eigener Teilnehmer. Die
// Verteilung zwischen den Teilnehmern macht Virtual (jede Verbindung bekommt alles außer dem eigenen); Bus::Tcp liefert
// zwischen seinen Plätzen nichts quer.
//
// Einstellungen: nur IP (numerisch, v4 oder v6, Vorgabe 127.0.0.1) und Port (Pflicht). Je Platz ein optionaler Name,
// der als Hallo (00h) hinausgeht - als allererste Nachricht und nach jedem Neuaufbau erneut; ohne Namen kein Hallo.
//
// Nachrichten: [Länge, 2 Byte big-endian][Typ][Nutzdaten], die Länge zählt Typ und Nutzdaten.
//   hinaus: 00h Hallo (Name), 01h Telegramm (ein eigenes Telegramm des Emulators, samt Prüfsumme)
//   herein: 01h Telegramm -> busTelegram(); 03h Busspannung (00h aus, 01h an) -> busVoltage();
//           02h Quittung, 00h, unbekannte Typen und falsche Längen -> ignoriert und gezählt.
//
// Quittungen (Entscheid "Bus::Tcp quittiert alles selbst"): ein eigenes Telegramm wird noch im Aufruf von telegram()
// mit CCh beantwortet, eine Antwort von Virtual gibt es nicht - über TCP also weder Wiederholungen noch Arbitrierung.
// Die Antwort des Emulators auf ein Telegramm von Virtual wird verworfen und gezählt. CCh bekommt jedes Telegramm, das
// hinausgeht, auch ein ungültiger Rahmen (Virtual verwirft und zählt ihn). FFh ("niemand quittiert", der Emulator
// wiederholt und meldet zuletzt ein negatives L_Data.con) nur, wenn es gar nicht hinauskommt: keine Verbindung, Abbruch
// erkannt, Sendepuffer voll.
//
// "Linie frei": weil Virtual Quittungen nur an den Sender schickt, liefert Bus::Tcp dem Emulator FFh (busAcknowledge()),
// sobald er auf ein fremdes Telegramm geantwortet hat. Erst danach kommt das nächste Telegramm dieser Verbindung.
//
// Busspannung je Verbindung: aus, bis Virtual 03h 01h schickt (direkt nach dem Verbindungsaufbau). Ein Abbruch schaltet
// nur den Emulator dieses Platzes stromlos, der Neuaufbau folgt nach TPUART_EMULATOR_TCP_RECONNECT_MS.
//
// ANGETRIEBEN WIRD ALLES AUS loop(), das der Host regelmäßig ruft: Verbindungsaufbau, Lesen, Schreiben, Zustellen.
// Nichts blockiert (nicht blockierende Sockets), es gibt keine Threads. Fremde Telegramme und "Linie frei" werden nur
// aus loop() zugestellt, nie aus einem Rückruf des Emulators heraus (acknowledge() merkt nur vor) - so kann keine
// Zustellung eine weitere auslösen. Einzige Ausnahme ist die Quittung des eigenen Telegramms: sie kommt bewusst
// synchron noch im Aufruf von telegram() (siehe oben); die Kette daraus (FFh -> Wiederholung -> telegram()) begrenzt
// der NACK-Zähler des Emulators.
//
// Lebensdauer: ein Emulator wird vor seiner Zerstörung abgehängt, oder die Tcp endet zuerst (ihr Destruktor schließt
// alle Verbindungen und hängt alle ab).
class Tcp : public Abstract
{
  public:
    static constexpr uint8_t MESSAGE_HELLO = 0x00;
    static constexpr uint8_t MESSAGE_TELEGRAM = 0x01;
    static constexpr uint8_t MESSAGE_ACKNOWLEDGE = 0x02;
    static constexpr uint8_t MESSAGE_BUS_VOLTAGE = 0x03;

    // Höchste Länge eines Namens im Hallo in Bytes (UTF-8).
    static constexpr uint8_t NAME_LENGTH_MAX = 32;

    enum class State : uint8_t
    {
        Detached,   // kein Emulator auf diesem Platz
        Waiting,    // Wartezeit vor dem nächsten Verbindungsversuch
        Connecting, // Verbindungsaufbau läuft
        Connected,  // verbunden
    };

    // Zähler je Platz, seit dem Anhängen (über Neuaufbauten hinweg).
    struct Counters
    {
        uint32_t _connects;              // gelungene Verbindungsaufbauten
        uint32_t _telegramsIn;           // 01h von Virtual, dem Emulator zugestellt
        uint32_t _telegramsOut;          // 01h an Virtual (in den Sendepuffer gelegt)
        uint32_t _unconfirmed;           // eigene Telegramme, die FFh statt CCh bekamen
        uint32_t _acknowledgesDiscarded; // Antworten des Emulators auf Telegramme von Virtual, verworfen
        uint32_t _acknowledgesIgnored;   // 02h von Virtual, ignoriert
        uint32_t _ignored;               // 00h, unbekannte Typen, falsche Längen von Virtual, ignoriert
    };

    // port ist Pflicht; ip numerisch (v4 oder v6). Verbunden wird erst in loop().
    explicit Tcp(uint16_t port, const char *ip = "127.0.0.1");
    ~Tcp() override;

    Tcp(const Tcp &) = delete;
    Tcp &operator=(const Tcp &) = delete;

    // Trägt den Emulator auf einem freien Platz ein, gibt ihm die Linie (Emulator::Abstract::attach()) und schaltet ihn
    // stromlos, bis seine Verbindung steht und Virtual Spannung meldet; der erste Verbindungsversuch folgt im nächsten
    // loop(). name (UTF-8, 1 ... NAME_LENGTH_MAX Byte) geht als Hallo hinaus, nullptr oder "" = kein Hallo. false, wenn alle
    // Plätze belegt sind oder der Name zu lang ist. Ein schon eingetragener bleibt (true, Name unverändert).
    bool attach(Emulator::Abstract &chip, const char *name = nullptr);

    // Schließt seine Verbindung und hängt ab. Die Busspannung des Emulators bleibt, wie sie ist.
    void detach(Emulator::Abstract &chip);

    // Treibt alle Verbindungen: Aufbau und Neuaufbau, Schreiben, Lesen, Zustellen. Blockiert nie.
    void loop();

    State state(const Emulator::Abstract &chip) const;
    Counters counters(const Emulator::Abstract &chip) const; // alles 0 für einen nicht eingetragenen
    size_t queued(const Emulator::Abstract &chip) const;     // Bytes im Sendepuffer, noch nicht an den Socket übergeben

    // ---- Bus::Abstract, vom Emulator ----

    void telegram(Emulator::Abstract &from, const uint8_t *data, uint16_t length) override;
    void acknowledge(Emulator::Abstract &from, uint8_t value) override;

  private:
    struct Connection
    {
        Emulator::Abstract *_chip;
        intptr_t _socket; // -1 = keiner (Windows: INVALID_SOCKET hat dieselbe Bitbreite)
        State _state;
        uint32_t _retryAt; // millis(), ab dem der nächste Versuch läuft
        bool _broken;      // Abbruch erkannt, wird am Ende von loop() geschlossen

        char _name[NAME_LENGTH_MAX];
        uint8_t _nameLength;

        uint8_t _rx[TPUART_EMULATOR_TCP_RX_BUFFER];
        size_t _rxLength;
        size_t _skip; // Bytes einer überlangen Nachricht, die noch zu überlesen sind

        uint8_t _tx[TPUART_EMULATOR_TCP_TX_BUFFER];
        size_t _txLength;

        bool _open;     // ein Telegramm von Virtual ist zugestellt, die Antwort des Emulators steht aus
        bool _lineFree; // die Antwort kam, "Linie frei" (FFh) ist noch zuzustellen

        Counters _counters;
    };

    char _ip[64];
    uint16_t _port;
    Connection _connections[TPUART_EMULATOR_BUS_SLOTS];

    int slotOf(const Emulator::Abstract &chip) const;

    void startConnect(Connection &connection);
    void checkConnect(Connection &connection);
    void connected(Connection &connection);
    void disconnect(Connection &connection);
    void closeSocket(Connection &connection);

    void flush(Connection &connection);
    void receive(Connection &connection);
    void process(Connection &connection);
    void deliverLineFree(Connection &connection);

    bool enqueue(Connection &connection, uint8_t type, const uint8_t *payload, size_t length);
};

} // namespace Bus
} // namespace Emulator
} // namespace TPUart

#endif // TPUART_EMULATOR_TCP
