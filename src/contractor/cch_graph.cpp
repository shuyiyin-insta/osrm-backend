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

unsigned addWeights(const unsigned first, const unsigned second)
{
    BOOST_ASSERT(first <= Infinity && second <= Infinity);
    return std::min(Infinity, first + second);
}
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

template <bool RecordWitnesses>
static void customize(const Topology &topology,
                      std::span<const unsigned> input_weights,
                      Metric &metric,
                      std::span<NodeID> forward_witnesses,
                      std::span<NodeID> backward_witnesses)
{
    BOOST_ASSERT(input_weights.size() == topology.InputToUp.size());
    metric.Forward.assign(topology.numArcs(), Infinity);
    metric.Backward.assign(topology.numArcs(), Infinity);
    if constexpr (RecordWitnesses)
    {
        BOOST_ASSERT(forward_witnesses.size() == topology.numArcs());
        BOOST_ASSERT(backward_witnesses.size() == topology.numArcs());
        std::ranges::fill(forward_witnesses, SPECIAL_NODEID);
        std::ranges::fill(backward_witnesses, SPECIAL_NODEID);
    }
    for (std::size_t input = 0; input < input_weights.size(); ++input)
    {
        BOOST_ASSERT(input_weights[input] <= Infinity);
        const auto edge = topology.InputToUp[input];
        if (edge == InvalidEdge)
            continue;
        auto &weight = topology.InputIsUpward[input] ? metric.Forward[edge] : metric.Backward[edge];
        weight = std::min(weight, input_weights[input]);
    }

    // Process a parent row only after all lower child rows are final. In the fill graph
    // every pair of higher neighbors of a lower node is adjacent, so the lookup is total.
    std::vector<EdgeID> arc_by_head(topology.numNodes(), InvalidEdge);
    for (NodeID middle = 0; middle < topology.numNodes(); ++middle)
    {
        const auto row_begin = topology.UpFirstOut[middle];
        const auto row_end = topology.UpFirstOut[middle + 1];
        if (row_begin == row_end)
            continue;
        for (EdgeID parent = row_begin; parent < row_end; ++parent)
            arc_by_head[topology.UpHead[parent]] = parent;

        for (auto down = topology.DownFirstOut[middle]; down < topology.DownFirstOut[middle + 1];
             ++down)
        {
            const auto first = topology.DownToUp[down];
            const auto forward_first = metric.Forward[first];
            const auto backward_first = metric.Backward[first];
            if (forward_first == Infinity && backward_first == Infinity)
                continue;
            const auto lower = topology.DownHead[down];
            const auto end = topology.UpFirstOut[lower + 1];
            for (EdgeID second = first + 1; second < end; ++second)
            {
                const auto parent = arc_by_head[topology.UpHead[second]];
                BOOST_ASSERT(parent >= row_begin && parent < row_end &&
                             topology.UpHead[parent] == topology.UpHead[second]);
                const auto forward = addWeights(backward_first, metric.Forward[second]);
                const auto backward = addWeights(metric.Backward[second], forward_first);
                if constexpr (RecordWitnesses)
                {
                    // Down rows are sorted by rank: direct arcs win ties, followed by the
                    // lowest intermediate rank, as in native witness materialization.
                    if (forward < metric.Forward[parent])
                    {
                        metric.Forward[parent] = forward;
                        forward_witnesses[parent] = lower;
                    }
                    if (backward < metric.Backward[parent])
                    {
                        metric.Backward[parent] = backward;
                        backward_witnesses[parent] = lower;
                    }
                }
                else
                {
                    metric.Forward[parent] = std::min(metric.Forward[parent], forward);
                    metric.Backward[parent] = std::min(metric.Backward[parent], backward);
                }
            }
        }
    }
}

void customizeMetric(const Topology &topology,
                     std::span<const unsigned> input_weights,
                     Metric &metric,
                     std::span<NodeID> forward_witnesses,
                     std::span<NodeID> backward_witnesses)
{
    if (forward_witnesses.empty() && backward_witnesses.empty())
        customize<false>(topology, input_weights, metric, {}, {});
    else
        customize<true>(topology, input_weights, metric, forward_witnesses, backward_witnesses);
}

} // namespace osrm::contractor::cch
