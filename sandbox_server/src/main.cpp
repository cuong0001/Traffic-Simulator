// traffic_sandbox [--port N] [--scenario id] [--no-open] [--root dir] [--data dir]
// Serves the 3D sandbox to this computer only and runs the simulation behind it.
#ifdef _WIN32
  #define WIN32_LEAN_AND_MEAN
  #define NOMINMAX
  #include <windows.h>
  #include <mmsystem.h>
#endif

#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <thread>

#include "sandbox/session.hpp"
#include "server/WebSocketServer.hpp"

namespace {

void open_browser(const std::string& url) {
#ifdef _WIN32
    std::system(("start \"\" \"" + url + "\"").c_str());
#elif __APPLE__
    if (std::system(("open '" + url + "'").c_str())) {}
#else
    if (std::system(("xdg-open '" + url + "' >/dev/null 2>&1 &").c_str())) {}
#endif
}

}  // namespace

int main(int argc, char** argv) {
    int port = 8080;
    bool open = true, port_given = false;
    std::string scenario = "rush_hour", root = "web_3d", data = "data";
    try {
        for (int i = 1; i < argc; ++i) {
            const std::string a = argv[i];
            const auto value = [&]() -> std::string {
                if (i + 1 >= argc) throw std::invalid_argument(a + " needs a value");
                return argv[++i];
            };
            if (a == "--port") { port = std::stoi(value()); port_given = true; }
            else if (a == "--scenario") scenario = value();
            else if (a == "--root") root = value();
            else if (a == "--data") data = value();
            else if (a == "--no-open") open = false;
            else throw std::invalid_argument("unknown option " + a);
        }
        if (port < 1 || port > 65535) throw std::invalid_argument("the port must be between 1 and 65535");
        if (!std::filesystem::exists(root + "/index.html"))
            throw std::invalid_argument("cannot find " + root + "/index.html - run this from the repository folder");
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\nusage: traffic_sandbox [--port N] [--scenario id] [--no-open] [--root dir] [--data dir]\n";
        return 2;
    }

#ifdef _WIN32
    timeBeginPeriod(1);  // otherwise a 16 ms sleep can take 31
#endif

    std::unique_ptr<sandbox::Session> session;
    try {
        session = std::make_unique<sandbox::Session>(scenario, data);
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\nscenarios:";
        for (const auto& s : sim::scenario_list()) std::cerr << " " << s.id;
        for (const auto& p : sandbox::list_presets(data)) std::cerr << " " << p.id;
        std::cerr << "\n";
        return 2;
    }
    std::thread loop([&] { session->run(); });

    // Take the next free port when nobody asked for a particular one.
    for (int k = 0; k < (port_given ? 1 : 10); ++k, ++port) {
        HttpServer::Options o;
        o.loopback_only = true;
        o.index = "/index.html";
        o.socket_path = "/ws";
        o.largest_message = std::size_t{24} << 20;  // a downloaded map with all its buildings
        o.socket = session->events();
        o.ready = [&, port] {
            const std::string url = "http://localhost:" + std::to_string(port) + "/";
            std::cout << "3D Urban Traffic Sandbox is running at " << url << "\nCtrl+C stops it." << std::endl;
            if (open) open_browser(url);
        };
        HttpServer server(port, root, [](const std::string&, const HttpServer::Params&, const std::string&) -> std::string {
            throw std::invalid_argument("this server has no REST interface");
        }, o);
        server.run();  // comes back only if the port could not be opened
    }
    session->stop();
    loop.join();
    return 1;
}
