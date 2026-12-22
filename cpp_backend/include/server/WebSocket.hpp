#pragma once
// The server side of RFC 6455, enough for one browser page: handshake, framing,
// ping, close. It never touches a socket; the owner supplies send and receive.

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

class WebSocket {
public:
    // send: true when every byte was handed over. recv: bytes read, <= 0 at the end.
    using SendFn = std::function<bool(const char*, std::size_t)>;
    using RecvFn = std::function<long(char*, std::size_t)>;
    using AbortFn = std::function<void()>;  // must make a blocked send or recv return

    WebSocket(SendFn send, RecvFn recv, AbortFn abort, std::size_t largest_message = std::size_t{1} << 20)
        : send_(std::move(send)), recv_(std::move(recv)), abort_(std::move(abort)), largest_message_(largest_message) {}

    // Neither call blocks: a writer thread does the sending, so one slow reader
    // cannot hold up whoever produces the data.
    void send_text(const std::string& text);
    void send_latest(const std::string& bytes);  // replaces an earlier one not sent yet
    void close();

    // Both return when the connection is over.
    void read_loop(std::string buffered, const std::function<void(std::string)>& on_text);
    void write_loop();

    static std::string accept_key(const std::string& client_key);
    static std::string frame(uint8_t opcode, const std::string& payload);

private:
    static constexpr std::size_t kMaxQueued = 64u << 20;   // to the browser: it stopped reading

    void enqueue(std::string bytes);

    SendFn send_;
    RecvFn recv_;
    AbortFn abort_;
    const std::size_t largest_message_;  // from the browser
    std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<std::string> queue_;
    std::string latest_;
    std::size_t queued_ = 0;
    bool closed_ = false;
};

struct WebSocketEvents {
    std::function<void(const std::shared_ptr<WebSocket>&)> opened, closed;
    std::function<void(const std::shared_ptr<WebSocket>&, std::string)> message;
};
