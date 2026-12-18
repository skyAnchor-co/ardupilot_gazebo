#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "comm/SaByteSink.hpp"

namespace sa
{

// Minimal WebSocket server (RFC 6455) for one client, e.g. ARC Web on ws://localhost:<port>.
// Every send() goes to the client as one binary frame. Binary frames from the client
// are returned by takeReceived(); close and ping are answered.
// All sockets are non-blocking and only touched inside send(), so it never blocks Gazebo.
class SaWebSocketServer : public SaByteSink
{
public:
    explicit SaWebSocketServer(std::uint16_t port);
    ~SaWebSocketServer() override;

    SaWebSocketServer(const SaWebSocketServer&) = delete;
    SaWebSocketServer& operator=(const SaWebSocketServer&) = delete;

    // Accepts a client, completes its handshake, drains what it sent, then sends the bytes.
    void send(const std::vector<std::uint8_t>& bytes) override;

    // Unmasked payload of the binary frames received from the client since the last call.
    std::vector<std::uint8_t> takeReceived() override;

private:
    enum class ClientState
    {
        None,      // waiting for a TCP connection
        Handshake, // connected, waiting for the full HTTP upgrade request
        Open       // WebSocket frames can be exchanged
    };

    bool openListener();
    void acceptClient();
    void readHandshake();
    void readFrames();
    bool sendFrame(std::uint8_t opcode, const std::uint8_t* payload, std::size_t len);
    bool writeAll(const std::uint8_t* data, std::size_t len);
    // Appends everything the client has sent to m_rx. Returns false when the client is gone.
    bool receiveAvailable();
    void closeClient(const char* reason);

    std::uint16_t m_port;
    int m_listenFd {-1};
    int m_clientFd {-1};
    ClientState m_state {ClientState::None};
    std::vector<std::uint8_t> m_rx;       // bytes received from the client, not parsed yet
    std::vector<std::uint8_t> m_received; // payload of binary frames, until takeReceived()
};

} // namespace sa
