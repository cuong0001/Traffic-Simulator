#pragma once
// Private to the importer: the street graph, before it has width.
#include <array>
#include <map>
#include <string>
#include <vector>

#include "sim_core/map_import.hpp"

namespace sim::import {

using Line = std::vector<Vec2>;

double length_of(const Line& l);
Vec2 point_at(const Line& l, double s);
Line simplify(const Line& l, double tolerance);

struct Attr {
    std::string name, kind;
    double rank = 2, speed = 8.3;
    int fwd = 1, bwd = 1;  // lanes each way; bwd = 0 for a one-way road
    double lane_w = 3.5;
};

struct Node {
    Vec2 p;
    bool portal = false, signal = false, crossing = false, crossing_signals = false;
    std::vector<int> ends;  // chains that end here; one that starts and ends here is listed twice
    bool alive() const { return !ends.empty(); }
};

struct Mark { double s; bool signal, crossing, crossing_signals; };
struct Span { double s0, s1; int level; };

// A stretch of road between two places where something can happen.
struct Chain {
    int a = -1, b = -1;
    Line pts;
    Attr at;
    bool ring = false, alive = true;
    double len = 0;
    std::vector<std::pair<Attr, double>> parts;  // what it was joined from, with lengths
    std::vector<Mark> marks;
    std::vector<Span> spans;
    bool oneway() const { return at.bwd == 0; }
    int other(int n) const { return a == n ? b : a; }
    double half_width() const { return (at.fwd + at.bwd) * at.lane_w / 2; }
};

class StreetGraph {
public:
    StreetGraph(const MapSpec& spec, ImportReport& report);

    std::vector<Node> nodes;
    std::vector<Chain> chains;

    int degree(int n) const { return static_cast<int>(nodes[n].ends.size()); }
    // Unit vector leaving node `n` along chain `c`; `end` picks the end when both are at n.
    Vec2 leaving(int c, int end, double reach = 14) const;
    bool leaves(int c, int end) const { return end == 0 || !chains[c].oneway(); }   // may be driven away from that end
    bool arrives(int c, int end) const { return end == 1 || !chains[c].oneway(); }  // may be driven towards that end

private:
    void read(const MapSpec& spec);
    int add_node(Vec2 p);
    void add_chain(int a, int b, const Attr& at, bool ring, int level);
    void detach(int c);
    void reverse(Chain& c);
    void contract_short();
    void join_all();
    bool join_at(int n);
    void drop_twins();
    void cut_rim();
    bool drop_stubs();
    bool drop_traps();
    void drop_islands();
    void finish_shapes();
    double radius_;
    ImportReport& rep_;
};

}  // namespace sim::import
