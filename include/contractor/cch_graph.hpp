#ifndef OSRM_CONTRACTOR_CCH_GRAPH_HPP_
#define OSRM_CONTRACTOR_CCH_GRAPH_HPP_

#include "util/typedefs.hpp"

#include <limits>
#include <optional>
#include <span>
#include <vector>

namespace osrm::contractor::cch
{

struct Arc
{
    NodeID Source;
    NodeID Target;
    EdgeID RecordIndex;
};

struct Topology
{
    std::vector<NodeID> Order, UpHead, DownHead;
    std::vector<EdgeID> UpFirstOut, DownFirstOut, DownToUp, InputToUp;
    std::vector<bool> InputIsUpward;

    unsigned numNodes() const;
    unsigned numArcs() const;
};

constexpr unsigned Infinity = std::numeric_limits<int>::max();

// Order maps rank to original node ID. Input mappings and weights follow span order,
// not RecordIndex. Self-loops map to the invalid EdgeID and do not affect the metric.
std::optional<Topology> buildTopology(std::vector<NodeID> order, std::span<const Arc> arcs);
} // namespace osrm::contractor::cch

#endif
