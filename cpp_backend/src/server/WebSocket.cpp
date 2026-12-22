#include "server/WebSocket.hpp"

#include <array>

namespace {

enum Opcode : uint8_t { Continuation = 0, Text = 1, Binary = 2, Close = 8, Ping = 9, Pong = 10 };

std::array<uint8_t, 20> sha1(std::string m) {
    uint32_t h[5] = {0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0};
    const auto rol = [](uint32_t v, int n) { return (v << n) | (v >> (32 - n)); };
    const uint64_t bits = static_cast<uint64_t>(m.size()) * 8;
    m += static_cast<char>(0x80);
    while (m.size() % 64 != 56) m += '\0';
    for (int i = 7; i >= 0; --i) m += static_cast<char>(bits >> (8 * i));
    for (std::size_t at = 0; at < m.size(); at += 64) {
        uint32_t w[80];
        for (int i = 0; i < 16; ++i) {
            w[i] = 0;
            for (int b = 0; b < 4; ++b) w[i] = (w[i] << 8) | static_cast<uint8_t>(m[at + i * 4 + b]);
        }
        for (int i = 16; i < 80; ++i) w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
        for (int i = 0; i < 80; ++i) {
            uint32_t f, k;
            if (i < 20) { f = (b & c) | (~b & d); k = 0x5A827999; }
            else if (i < 40) { f = b ^ c ^ d; k = 0x6ED9EBA1; }
            else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDC; }
            else { f = b ^ c ^ d; k = 0xCA62C1D6; }
            const uint32_t t = rol(a, 5) + f + e + k + w[i];
            e = d; d = c; c = rol(b, 30); b = a; a = t;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
    }
    std::array<uint8_t, 20> out{};
    for (int i = 0; i < 20; ++i) out[i] = static_cast<uint8_t>(h[i / 4] >> (24 - 8 * (i % 4)));
    return out;
}

template <class Bytes>
std::string base64(const Bytes& in) {
    static const char* digits = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    for (std::size_t i = 0; i < in.size(); i += 3) {
        const std::size_t left = in.size() - i;
        const uint32_t v = static_cast<uint32_t>(in[i]) << 16 | (left > 1 ? in[i + 1] : 0) << 8 | (left > 2 ? in[i + 2] : 0);
        out += digits[v >> 18 & 63];
        out += digits[v >> 12 & 63];
        out += left > 1 ? digits[v >> 6 & 63] : '=';
        out += left > 2 ? digits[v & 63] : '=';
    }
    return out;
}

}  // namespace

std::string WebSocket::accept_key(const std::string& client_key) {
    return base64(sha1(client_key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"));
}

std::string WebSocket::frame(uint8_t opcode, const std::string& payload) {
    std::string f;
    f.reserve(payload.size() + 10);
    f += static_cast<char>(0x80 | opcode);
    const uint64_t n = payload.size();
    const int extra = n < 126 ? 0 : n < 65536 ? 2 : 8;
    f += static_cast<char>(extra == 0 ? n : extra == 2 ? 126 : 127);
    for (int i = extra - 1; i >= 0; --i) f += static_cast<char>(n >> (8 * i));
    return f += payload;
}

void WebSocket::enqueue(std::string bytes) {
    bool overflow = false;
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (closed_) return;
        queued_ += bytes.size();
        queue_.push_back(std::move(bytes));
        overflow = queued_ > kMaxQueued;
    }
    if (overflow) close();
    wake_.notify_one();
}

void WebSocket::send_text(const std::string& text) { enqueue(frame(Text, text)); }

void WebSocket::send_latest(const std::string& bytes) {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (closed_) return;
        latest_ = frame(Binary, bytes);
    }
    wake_.notify_one();
}

void WebSocket::close() {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (closed_) return;
        closed_ = true;
    }
    wake_.notify_all();
    abort_();
}

void WebSocket::write_loop() {
    std::unique_lock<std::mutex> lock(mutex_);
    while (true) {
        wake_.wait(lock, [&] { return closed_ || !queue_.empty() || !latest_.empty(); });
        if (closed_) return;
        std::string out;
        if (!queue_.empty()) {
            out = std::move(queue_.front());
            queue_.pop_front();
            queued_ -= out.size();
        } else {
            out.swap(latest_);
        }
        lock.unlock();
        const bool ok = send_(out.data(), out.size());
        if (!ok) { close(); return; }
        lock.lock();
    }
}

void WebSocket::read_loop(std::string buf, const std::function<void(std::string)>& on_text) {
    char chunk[4096];
    std::string message;
    bool in_message = false;
    const auto need = [&](std::size_t n) {
        while (buf.size() < n) {
            const long got = recv_(chunk, sizeof(chunk));
            if (got <= 0) return false;
            buf.append(chunk, static_cast<std::size_t>(got));
        }
        return true;
    };
    while (need(2)) {
        const uint8_t b0 = static_cast<uint8_t>(buf[0]), b1 = static_cast<uint8_t>(buf[1]);
        const bool fin = b0 & 0x80, control = b0 & 0x08;
        const uint8_t opcode = b0 & 0x0F;
        uint64_t n = b1 & 0x7F;
        // Browsers always mask, never use the reserved bits and keep control frames short.
        if (!(b1 & 0x80) || (b0 & 0x70) || (control && (!fin || n > 125))) break;
        const std::size_t extra = n == 126 ? 2 : n == 127 ? 8 : 0;
        if (!need(2 + extra + 4)) break;
        if (extra) {
            n = 0;
            for (std::size_t i = 0; i < extra; ++i) n = n << 8 | static_cast<uint8_t>(buf[2 + i]);
        }
        if (n > largest_message_ || message.size() + n > largest_message_) break;
        const std::size_t head = 2 + extra + 4, len = static_cast<std::size_t>(n);
        if (!need(head + len)) break;
        std::string payload = buf.substr(head, len);
        for (std::size_t i = 0; i < len; ++i) payload[i] = static_cast<char>(payload[i] ^ buf[head - 4 + i % 4]);
        buf.erase(0, head + len);

        if (opcode == Close) break;
        if (opcode == Ping) { enqueue(frame(Pong, payload)); continue; }
        if (opcode == Pong) continue;
        if ((opcode != Continuation) == in_message) break;  // a new message inside another, or a loose tail
        if (opcode == Binary || opcode > Binary) break;     // this protocol has no binary commands
        message += payload;
        in_message = !fin;
        if (fin) { on_text(std::move(message)); message.clear(); }
    }
    close();
}
