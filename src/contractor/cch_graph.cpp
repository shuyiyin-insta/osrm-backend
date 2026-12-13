#include "contractor/cch_graph.hpp"

#include <boost/assert.hpp>

#include <algorithm>
#include <iterator>
#include <utility>

namespace osrm::contractor::cch
{
namespace
{
constexpr auto InvalidEdge = std::numeric_limits<EdgeID>::max();

} // namespace

unsigned Topology::numNodes() const { return static_cast<unsigned>(Order.size()); }
unsigned Topology::numArcs() const { return static_cast<unsigned>(UpHead.size()); }

std::optional<Topology> buildTopology(std::vector<NodeID> order, std::span<const Arc> arcs)
{
    if (order.size() >= std::numeric_limits<NodeID>::max() || arcs.size() >= InvalidEdge)
        return std::nullopt;

    const auto node_count = static_cast<unsigned>(order.size());
    std::vector<NodeID> rank(node_count, std::numeric_limits<NodeID>::max());
    for (NodeID index = 0; index < node_count; ++index)
    {
        const auto node = order[index];
        if (node >= node_count || rank[node] != std::numeric_limits<NodeID>::max())
            return std::nullopt;
        rank[node] = index;
    }

    std::vector<std::vector<NodeID>> higher(node_count);
    for (const auto &arc : arcs)
    {
        if (arc.Source >= node_count || arc.Target >= node_count)
            return std::nullopt;
        const auto source = rank[arc.Source];
        const auto target = rank[arc.Target];
        if (source != target)
            higher[std::min(source, target)].push_back(std::max(source, target));
    }
    for (auto &row : higher)
    {
        std::sort(row.begin(), row.end());
        row.erase(std::unique(row.begin(), row.end()), row.end());
    }

    Topology topology;
    topology.Order = std::move(order);
    topology.UpFirstOut.reserve(static_cast<std::size_t>(node_count) + 1);
    topology.UpFirstOut.push_back(0);
    std::vector<NodeID> merged;
    for (NodeID node = 0; node < node_count; ++node)
    {
        const auto &row = higher[node];
        if (row.size() >= InvalidEdge - topology.UpHead.size())
            return std::nullopt;
        topology.UpHead.insert(topology.UpHead.end(), row.begin(), row.end());
        topology.UpFirstOut.push_back(static_cast<EdgeID>(topology.UpHead.size()));
        if (!row.empty())
        {
            // Propagating to the elimination-tree parent creates the full fill graph.
            auto &parent_row = higher[row.front()];
            merged.clear();
            std::set_union(parent_row.begin(),
                           parent_row.end(),
                           std::next(row.begin()),
                           row.end(),
                           std::back_inserter(merged));
            parent_row.swap(merged);
        }
        std::vector<NodeID>().swap(higher[node]);
    }

    topology.DownFirstOut.assign(static_cast<std::size_t>(node_count) + 1, 0);
    for (const auto head : topology.UpHead)
        ++topology.DownFirstOut[head + 1];
    for (NodeID node = 0; node < node_count; ++node)
        topology.DownFirstOut[node + 1] += topology.DownFirstOut[node];
    topology.DownHead.resize(topology.numArcs());
    topology.DownToUp.resize(topology.numArcs());
    auto next = topology.DownFirstOut;
    for (NodeID tail = 0; tail < node_count; ++tail)
        for (auto edge = topology.UpFirstOut[tail]; edge < topology.UpFirstOut[tail + 1]; ++edge)
        {
            const auto position = next[topology.UpHead[edge]]++;
            topology.DownHead[position] = tail;
            topology.DownToUp[position] = edge;
        }

    topology.InputToUp.reserve(arcs.size());
    topology.InputIsUpward.reserve(arcs.size());
    for (const auto &arc : arcs)
    {
        const auto source = rank[arc.Source];
        const auto target = rank[arc.Target];
        topology.InputIsUpward.push_back(source < target);
        if (source == target)
        {
            topology.InputToUp.push_back(InvalidEdge);
            continue;
        }
        const auto tail = std::min(source, target);
        const auto head = std::max(source, target);
        const auto begin = topology.UpHead.begin() + topology.UpFirstOut[tail];
        const auto end = topology.UpHead.begin() + topology.UpFirstOut[tail + 1];
        const auto found = std::lower_bound(begin, end, head);
        BOOST_ASSERT(found != end && *found == head);
        topology.InputToUp.push_back(static_cast<EdgeID>(found - topology.UpHead.begin()));
    }
    return topology;
}

} // namespace osrm::contractor::cch
