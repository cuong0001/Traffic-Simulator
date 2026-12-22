#include "server/WebSocketServer.hpp"

#ifdef _WIN32
  #ifndef WIN32_LEAN_AND_MEAN
    #define WIN32_LEAN_AND_MEAN
  #endif
  #include <winsock2.h>
  #include <ws2tcpip.h>
#else
  #include <arpa/inet.h>
  #include <netinet/in.h>
  #include <netinet/tcp.h>
  #include <sys/socket.h>
  #include <unistd.h>
#endif

#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <thread>
#include <utility>

namespace {

constexpr int kRecvTimeoutMs = 15000;
constexpr int kMaxKeepAliveRequests = 10000;

// Small portability layer: Winsock vs BSD sockets.
#ifdef _WIN32
using socket_t = SOCKET;
constexpr socket_t kInvalidSocket = INVALID_SOCKET;
void close_socket(socket_t s) { ::closesocket(s); }

struct WinsockInit {
    WinsockInit() {
        WSADATA data;
        if (WSAStartup(MAKEWORD(2, 2), &data) != 0) std::cerr << "WSAStartup failed\n";
    }
    ~WinsockInit() { WSACleanup(); }
};
#else
using socket_t = int;
constexpr socket_t kInvalidSocket = -1;
void close_socket(socket_t s) { ::close(s); }
#endif

bool send_all(socket_t fd, const char* data, std::size_t size) {
    std::size_t sent = 0;
    while (sent < size) {
#ifdef _WIN32
        const int n = ::send(fd, data + sent, static_cast<int>(size - sent), 0);
#else
        const ssize_t n = ::send(fd, data + sent, size - sent, MSG_NOSIGNAL);
#endif
        if (n <= 0) return false;
        sent += static_cast<std::size_t>(n);
    }
    return true;
}

void send_all(socket_t fd, const std::string& data) { send_all(fd, data.data(), data.size()); }

void set_recv_timeout(socket_t fd, int ms) {  // 0 waits for ever
#ifdef _WIN32
    const DWORD timeout_ms = static_cast<DWORD>(ms);
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout_ms), sizeof(timeout_ms));
#else
    timeval tv{};
    tv.tv_sec = ms / 1000;
    tv.tv_usec = (ms % 1000) * 1000;
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
#endif
}

void send_response(socket_t fd, const std::string& status, const std::string& content_type,
                   const std::string& body, bool keep_alive) {
    std::string response;
    response.reserve(body.size() + 192);
    response += "HTTP/1.1 ";
    response += status;
    response += "\r\nContent-Type: ";
    response += content_type;
    response += "\r\nContent-Length: ";
    response += std::to_string(body.size());
    response += "\r\nCache-Control: no-store\r\nConnection: ";
    response += keep_alive ? "keep-alive\r\nKeep-Alive: timeout=15\r\n\r\n" : "close\r\n\r\n";
    response += body;
    send_all(fd, response);
}

}  // namespace

HttpServer::HttpServer(int port, std::string document_root, ApiHandler api_handler)
    : HttpServer(port, std::move(document_root), std::move(api_handler), Options{}) {}

HttpServer::HttpServer(int port, std::string document_root, ApiHandler api_handler, Options options)
    : port_(port),
      document_root_(std::move(document_root)),
      api_handler_(std::move(api_handler)),
      options_(std::move(options)) {}

std::string HttpServer::url_decode(const std::string& in) {
    std::string out;
    out.reserve(in.size());
    for (std::size_t i = 0; i < in.size(); ++i) {
        if (in[i] == '%' && i + 2 < in.size()) {
            const std::string hex = in.substr(i + 1, 2);
            out += static_cast<char>(std::strtol(hex.c_str(), nullptr, 16));
            i += 2;
        } else if (in[i] == '+') {
            out += ' ';
        } else {
            out += in[i];
        }
    }
    return out;
}

HttpServer::Params HttpServer::parse_query(const std::string& query) {
    Params params;
    std::stringstream ss(query);
    std::string pair;
    while (std::getline(ss, pair, '&')) {
        const auto eq = pair.find('=');
        if (eq == std::string::npos) {
            params[url_decode(pair)] = "";
        } else {
            params[url_decode(pair.substr(0, eq))] = url_decode(pair.substr(eq + 1));
        }
    }
    return params;
}

std::string HttpServer::content_type_for(const std::string& path) {
    auto ends_with = [&](const char* suffix) {
        const std::size_t n = std::strlen(suffix);
        return path.size() >= n && path.compare(path.size() - n, n, suffix) == 0;
    };
    if (ends_with(".html")) return "text/html; charset=utf-8";
    if (ends_with(".css")) return "text/css; charset=utf-8";
    if (ends_with(".js")) return "application/javascript; charset=utf-8";
    if (ends_with(".json")) return "application/json";
    if (ends_with(".png")) return "image/png";
    if (ends_with(".jpg") || ends_with(".jpeg")) return "image/jpeg";
    if (ends_with(".svg")) return "image/svg+xml";
    if (ends_with(".ico")) return "image/x-icon";
    return "application/octet-stream";
}

void HttpServer::run() {
#ifdef _WIN32
    static WinsockInit winsock_init;  // once per process
#endif
    const socket_t server_fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd == kInvalidSocket) {
        std::cerr << "socket() failed\n";
        return;
    }
    const int enable = 1;
    int reuse = SO_REUSEADDR;
#ifdef _WIN32
    // On Windows SO_REUSEADDR lets two programs share a port, and the browser
    // then reaches either one. The sandbox would rather be told it is taken.
    if (options_.loopback_only) reuse = SO_EXCLUSIVEADDRUSE;
#endif
    ::setsockopt(server_fd, SOL_SOCKET, reuse,
                 reinterpret_cast<const char*>(&enable), sizeof(enable));

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(options_.loopback_only ? INADDR_LOOPBACK : INADDR_ANY);
    address.sin_port = htons(static_cast<uint16_t>(port_));

    if (::bind(server_fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0) {
        std::cerr << "bind() failed - is port " << port_ << " already in use?\n";
        close_socket(server_fd);
        return;
    }
    if (::listen(server_fd, 32) < 0) {
        std::cerr << "listen() failed\n";
        close_socket(server_fd);
        return;
    }

    if (options_.ready) {
        options_.ready();
    } else {
        std::cout << "  Urban Traffic Simulator running.\n"
                  << "  Open http://localhost:" << port_ << " in your browser.\n";
    }

    while (true) {
        const socket_t client_fd = ::accept(server_fd, nullptr, nullptr);
        if (client_fd == kInvalidSocket) continue;

        const int nodelay = 1;
        ::setsockopt(client_fd, IPPROTO_TCP, TCP_NODELAY,
                     reinterpret_cast<const char*>(&nodelay), sizeof(nodelay));
        set_recv_timeout(client_fd, kRecvTimeoutMs);
        std::thread([this, client_fd] {
            handle_client(static_cast<long long>(client_fd));
            close_socket(client_fd);
        }).detach();
    }
}

// Pull one header value out of a raw request head. Header names are
// case-insensitive per RFC 7230, so the search is done on a lowercased copy
// while the value is taken from the original.
static std::string header_value(const std::string& head, const std::string& name) {
    std::string lower = head;
    for (auto& c : lower) c = static_cast<char>(::tolower(c));
    const auto at = lower.find("\r\n" + name + ":");
    if (at == std::string::npos) return "";
    const auto start = at + name.size() + 3;
    const auto end = lower.find("\r\n", start);
    if (end == std::string::npos) return "";
    std::string v = head.substr(start, end - start);
    const auto b = v.find_first_not_of(" \t");
    if (b == std::string::npos) return "";
    const auto e = v.find_last_not_of(" \t");
    return v.substr(b, e - b + 1);
}

// A page on another web site can also open a socket to this machine. The browser
// says where the page came from, and checking the Host as well stops a foreign
// name that has been pointed at 127.0.0.1. Programs send no Origin.
bool HttpServer::same_site(const std::string& head) const {
    const std::string host = header_value(head, "host"), origin = header_value(head, "origin");
    if (!origin.empty() && origin != "http://" + host) return false;
    if (!options_.loopback_only) return true;
    const std::string port = ":" + std::to_string(port_);
    return host == "localhost" + port || host == "127.0.0.1" + port;
}

void HttpServer::serve_socket(long long client_handle, const std::string& head, std::string buffered) {
    const socket_t fd = static_cast<socket_t>(client_handle);
    const std::string key = header_value(head, "sec-websocket-key");
    if (key.empty() || header_value(head, "sec-websocket-version") != "13") {
        send_response(fd, "426 Upgrade Required", "text/plain", "this address speaks WebSocket", false);
        return;
    }
    if (!same_site(head)) {
        send_response(fd, "403 Forbidden", "text/plain", "forbidden", false);
        return;
    }
    send_all(fd, "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                 "Sec-WebSocket-Accept: " + WebSocket::accept_key(key) + "\r\n\r\n");
    set_recv_timeout(fd, 0);

    const auto ws = std::make_shared<WebSocket>(
        [fd](const char* data, std::size_t n) { return send_all(fd, data, n); },
        [fd](char* into, std::size_t n) { return static_cast<long>(::recv(fd, into, static_cast<int>(n), 0)); },
        [fd] { ::shutdown(fd, 2); }, options_.largest_message);
    std::thread writer([ws] { ws->write_loop(); });
    options_.socket.opened(ws);
    ws->read_loop(std::move(buffered), [&](std::string text) { options_.socket.message(ws, std::move(text)); });
    options_.socket.closed(ws);
    writer.join();
}

void HttpServer::handle_client(long long client_handle) {
    const socket_t client_fd = static_cast<socket_t>(client_handle);
    char chunk[8192];
    // Carried across loop iterations: one recv() on a keep-alive connection can
    // pull in the front of the NEXT request, and discarding that would stall.
    std::string pending;

    for (int served = 0; served < kMaxKeepAliveRequests; ++served) {
        // ---- read until the head is complete ------------------------------
        std::size_t head_end = pending.find("\r\n\r\n");
        while (head_end == std::string::npos) {
#ifdef _WIN32
            const int n = ::recv(client_fd, chunk, static_cast<int>(sizeof(chunk)), 0);
#else
            const ssize_t n = ::recv(client_fd, chunk, sizeof(chunk), 0);
#endif
            if (n <= 0) return;
            pending.append(chunk, static_cast<std::size_t>(n));
            if (pending.size() > kMaxBodyBytes) return;   // headers with no end
            head_end = pending.find("\r\n\r\n");
        }
        const std::string head = pending.substr(0, head_end + 4);

        std::istringstream request(head);
        std::string method, target, version;
        request >> method >> target >> version;
        if (method.empty() || target.empty()) {
            send_response(client_fd, "400 Bad Request", "text/plain", "bad request", false);
            return;
        }

        // ---- read the body, when the head announced one -------------------
        // Needed for map import: an OSM extract is megabytes, far past what a
        // query string can carry, so it arrives as a POST body.
        std::size_t content_length = 0;
        {
            const std::string cl = header_value(head, "content-length");
            if (!cl.empty()) {
                try {
                    content_length = static_cast<std::size_t>(std::stoull(cl));
                } catch (const std::exception&) {
                    content_length = 0;
                }
            }
        }
        if (content_length > kMaxBodyBytes) {
            send_response(client_fd, "413 Payload Too Large", "application/json",
                          "{\"ok\":false,\"error\":\"body too large\"}", false);
            return;
        }
        while (pending.size() < head.size() + content_length) {
#ifdef _WIN32
            const int n = ::recv(client_fd, chunk, static_cast<int>(sizeof(chunk)), 0);
#else
            const ssize_t n = ::recv(client_fd, chunk, sizeof(chunk), 0);
#endif
            if (n <= 0) return;   // client vanished mid-body
            pending.append(chunk, static_cast<std::size_t>(n));
        }
        const std::string body = pending.substr(head.size(), content_length);
        pending.erase(0, head.size() + content_length);


        std::string path = target;
        std::string query;
        const auto qm = target.find('?');
        if (qm != std::string::npos) {
            path = target.substr(0, qm);
            query = target.substr(qm + 1);
        }

        const std::string conn = header_value(head, "connection");
        bool client_wants_close = conn == "close" || conn == "Close" || conn == "CLOSE";
        const bool keep_alive = !client_wants_close && served + 1 < kMaxKeepAliveRequests &&
                                version.find("1.1") != std::string::npos;

        if (!options_.socket_path.empty() && path == options_.socket_path) {
            serve_socket(client_handle, head, std::move(pending));
            return;
        }

        // ---- API ----
        if (path.rfind("/api/", 0) == 0) {
            try {
                const std::string reply = api_handler_(path, parse_query(query), body);
                send_response(client_fd, "200 OK", "application/json", reply, keep_alive);
            } catch (const std::exception& e) {
                send_response(client_fd, "400 Bad Request", "application/json",
                              std::string("{\"error\":\"") + e.what() + "\"}", keep_alive);
            }
            if (!keep_alive) return;
            continue;
        }

        // ---- static files ----
        // The UI entry point lives in web_frontend/html/ and pulls assets from
        // ../css and ../js, so the document root is web_frontend and "/" serves
        // html/index.html.
        if (path == "/") path = options_.index;
        if (path.find("..") != std::string::npos) {
            send_response(client_fd, "403 Forbidden", "text/plain", "forbidden", false);
            return;
        }
        const std::string file_path = document_root_ + path;
        std::ifstream file(file_path, std::ios::binary);
        // Use is_open(): on MinGW, operator! reports "good" for a missing file
        // until an actual read, which would 200-serve an empty body.
        if (!file.is_open()) {
            send_response(client_fd, "404 Not Found", "text/plain", "not found: " + path,
                          keep_alive);
            if (!keep_alive) return;
            continue;
        }
        std::ostringstream content;
        content << file.rdbuf();
        send_response(client_fd, "200 OK", content_type_for(file_path), content.str(), keep_alive);
        if (!keep_alive) return;
    }
}
