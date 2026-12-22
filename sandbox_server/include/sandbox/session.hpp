#pragma once
// One simulated city, shared by every page that is open on it.
//
// The world belongs to the thread that calls run(). Connections only put
// messages into the inbox, so no simulation state is ever locked.
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "sandbox/encode.hpp"
#include "server/WebSocket.hpp"

namespace sandbox {

class Session {
public:
    // `scenario` is the id of a built-in scenario or of a map in <data>/osm.
    Session(const std::string& scenario, const std::string& data);
    const std::vector<Preset>& places() const { return presets_; }

    void run();   // returns after stop()
    void stop();
    WebSocketEvents events();

private:
    struct Client {
        std::shared_ptr<WebSocket> socket;
        uint32_t selected = 0;
        bool debug = false, debug_all = true;
    };
    struct Mail { enum Kind { Opened, Closed, Text } kind; std::shared_ptr<WebSocket> from; std::string text; };

    void post(Mail m);
    void drain_inbox();
    void on_text(Client& c, const std::string& text);
    json command(Client& c, const json& m);  // extra reply fields; throws to refuse

    void load(const std::string& id);
    void show(Place p);                      // makes it the world everybody sees
    json road_command(const std::string& what, const json& m);
    void advance(double real_seconds);
    void step_once();
    void publish(double now);
    void broadcast(const json& m);
    void say(const std::string& level, const std::string& text);

    std::vector<Preset> presets_;
    Place place_;
    sim::World& world() { return *place_.scene.world; }
    json opened_;                            // the file or map it was opened from, for "reset"
    std::size_t known_edges_ = 0;            // ribbons that were part of the `world` message
    uint64_t sent_roads_ = 0;
    uint32_t epoch_ = 0;

    bool paused_ = false, pause_on_overlap_ = false;
    double speed_ = 1.0, owed_ = 0;        // owed_: simulated seconds not stepped yet
    double physics_ms_ = 0;
    double achieved_ = 1.0, window_real_ = 0, window_sim_ = 0;
    uint64_t seen_overlaps_ = 0, seen_crashes_ = 0;
    double intensity_ = 50;                  // the slider; -1 when demand was set directly
    bool dirty_ = true;                    // something changed without a tick
    bool items_dirty_ = false;
    double last_snapshot_ = -1, last_status_ = -1, last_vehicle_ = -1, last_debug_ = -1;
    double sent_time_ = -1;

    std::vector<Client> clients_;
    std::mutex mutex_;
    std::condition_variable wake_;
    std::vector<Mail> inbox_;
    std::atomic<bool> stop_{false};
};

}  // namespace sandbox
