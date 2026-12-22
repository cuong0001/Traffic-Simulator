#pragma once
// A deliberately small HTTP/1.1 server on plain sockets (Winsock on Windows,
// BSD sockets elsewhere) — no libraries. Two jobs:
//   1. serve the static web UI (web_frontend/),
//   2. expose the simulation REST API under /api/... .
// The 3D sandbox also uses it for one WebSocket endpoint; see Options.

#include <cstddef>
#include <functional>
#include <map>
#include <string>

#include "server/WebSocket.hpp"

class HttpServer {
public:
    using Params = std::map<std::string, std::string>;          // ?a=b&c=d
    // `body` is the request body, empty for GET. It exists so a map can be
    // uploaded: an OSM extract is megabytes, which is far past what a query
    // string can carry.
    using ApiHandler = std::function<std::string(const std::string& path,
                                                 const Params& params,
                                                 const std::string& body)>;

    // Requests larger than this are refused rather than buffered. A city-sized
    // GeoJSON is a few MB; anything much past that is a mistake or an attack,
    // and this server reads the whole body into memory.
    static constexpr std::size_t kMaxBodyBytes = 64u * 1024u * 1024u;

    // Defaults are what the classic simulator uses.
    struct Options {
        bool loopback_only = false;                 // refuse other machines and other web sites
        std::string index = "/html/index.html";     // what "/" serves
        std::string socket_path;                    // empty: no WebSocket endpoint
        WebSocketEvents socket;                     // called on the connection's own thread
        std::size_t largest_message = std::size_t{1} << 20;  // bytes a browser may send at once
        std::function<void()> ready;                // called once listening, instead of the banner
    };

    HttpServer(int port, std::string document_root, ApiHandler api_handler);
    HttpServer(int port, std::string document_root, ApiHandler api_handler, Options options);

    // Blocking accept loop; each connection is served on its own thread.
    // Returns only when the port cannot be opened.
    void run();

private:
    void serve_socket(long long client_handle, const std::string& head, std::string buffered);
    bool same_site(const std::string& head) const;
    void handle_client(long long client_handle);
    static std::string url_decode(const std::string& in);
    static Params parse_query(const std::string& query);
    static std::string content_type_for(const std::string& path);

    int port_;
    std::string document_root_;
    ApiHandler api_handler_;
    Options options_;
};
