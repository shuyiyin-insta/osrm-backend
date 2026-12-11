#include "contractor/cch_export.hpp"

#include "contractor/cch_edge_merge.hpp"

#include <tbb/parallel_sort.h>

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <tuple>
#include <utility>

namespace osrm::contractor::cch
{
namespace
{
using Clock = std::chrono::steady_clock;
constexpr unsigned OriginalFlag = 1U << 31;
constexpr unsigned DurationLimit = 1U << 29; // Signed 30-bit field in native CH.

class Selection
{
  public:
    explicit Selection(EdgeID size) : m_bits((std::size_t{size} + 63) / 64, 0) {}

    bool contains(EdgeID i) const { return (m_bits[i / 64] & bit(i)) != 0; }

    void keep(EdgeID i) { m_bits[i / 64] |= bit(i); }

    void index()
    {
        m_offsets.resize(m_bits.size() + 1);
        for (std::size_t i = 0; i < m_bits.size(); ++i)
            m_offsets[i + 1] = m_offsets[i] + std::popcount(m_bits[i]);
    }

    EdgeID size() const { return m_offsets.back(); }

    EdgeID before(EdgeID i) const
    {
        const auto word = i / 64;
        const auto offset = i % 64;
        return m_offsets[word] + (offset ? std::popcount(m_bits[word] & (bit(i) - 1)) : 0);
    }

    EdgeID at(EdgeID i) const
    {
        BOOST_ASSERT(contains(i));
        return m_offsets[i / 64] + std::popcount(m_bits[i / 64] & (bit(i) - 1));
    }

  private:
    static std::uint64_t bit(EdgeID i) { return std::uint64_t{1} << (i % 64); }

    std::vector<std::uint64_t> m_bits;
    std::vector<EdgeID> m_offsets;
};

struct Direction
{
    explicit Direction(EdgeID size) : Kept(size), Choices(size, SPECIAL_EDGEID) {}

    Selection Kept;
    // A lower witness rank, or an input arc ID with OriginalFlag set.
    std::vector<EdgeID> Choices;
};

struct PathCost
{
    unsigned Duration = 0;
    EdgeDistance Distance{0};
};

struct Loop
{
    EdgeID Edge = SPECIAL_EDGEID;
    NodeID Via = SPECIAL_NODEID;
};

double elapsedSeconds(Clock::time_point start)
{ return std::chrono::duration<double>(Clock::now() - start).count(); }

std::vector<Loop> selectLoops(const Topology &topology, const Metric &metric)
{
    std::vector<Loop> loops(topology.numNodes());
    const auto weight = [&](EdgeID arc)
    { return arc == SPECIAL_EDGEID ? Infinity : metric.Forward[arc] + metric.Backward[arc]; };
    for (NodeID low = 0; low < topology.numNodes(); ++low)
        for (auto arc = topology.UpFirstOut[low]; arc < topology.UpFirstOut[low + 1]; ++arc)
        {
            auto &best = loops[topology.UpHead[arc]];
            if (weight(arc) < weight(best.Edge))
                best = {arc, low};
        }
    return loops;
}

bool seedOriginals(const Topology &topology,
                   const Metric &metric,
                   std::span<const unsigned> weights,
                   std::span<const Arc> arcs,
                   std::span<const extractor::EdgeBasedEdge> records,
                   std::span<const EdgeID> turn_mapping,
                   Direction &forward,
                   Direction &backward)
{
    const auto key = [&](EdgeID input)
    {
        const auto &data = records[arcs[input].RecordIndex].data;
        return std::make_tuple(data.duration, data.distance, turn_mapping[data.turn_id]);
    };
    for (EdgeID i = 0; i < arcs.size(); ++i)
    {
        const auto arc = topology.InputToUp[i];
        if (arc == SPECIAL_EDGEID || weights[i] == Infinity)
            continue;
        const bool upward = topology.InputIsUpward[i];
        if (weights[i] != (upward ? metric.Forward[arc] : metric.Backward[arc]))
            continue;
        const auto &data = records[arcs[i].RecordIndex].data;
        if (data.turn_id >= turn_mapping.size() || data.duration < 0 ||
            !std::isfinite(static_cast<EdgeDistance::value_type>(data.distance)))
            return false;
        auto &choice = (upward ? forward : backward).Choices[arc];
        if (choice == SPECIAL_EDGEID ||
            ((choice & OriginalFlag) && key(i) < key(choice & ~OriginalFlag)))
            choice = i | OriginalFlag;
    }
    return true;
}

EdgeID findUpArc(const Topology &topology, NodeID from, NodeID to)
{
    const auto begin = topology.UpHead.begin() + topology.UpFirstOut[from];
    const auto end = topology.UpHead.begin() + topology.UpFirstOut[from + 1];
    const auto found = std::lower_bound(begin, end, to);
    BOOST_ASSERT(found != end && *found == to);
    return static_cast<EdgeID>(found - topology.UpHead.begin());
}

bool appendEdge(EdgeAccumulator &out,
                NodeID source,
                NodeID target,
                unsigned weight,
                NodeID id,
                bool shortcut,
                const PathCost &cost,
                bool forward,
                unsigned mask)
{
    if (id >= OriginalFlag || cost.Duration >= DurationLimit ||
        !std::isfinite(static_cast<EdgeDistance::value_type>(cost.Distance)))
        return false;
    out.add(FilteredEdge{
        source,
        target,
        QueryEdge::EdgeData{id,
                            shortcut,
                            EdgeWeight{static_cast<EdgeWeight::value_type>(weight)},
                            EdgeDuration{static_cast<EdgeDuration::value_type>(cost.Duration)},
                            cost.Distance,
                            forward,
                            !forward},
        mask});
    return true;
}

bool emitEdges(const Topology &topology,
               const Metric &metric,
               std::span<const Arc> arcs,
               std::span<const extractor::EdgeBasedEdge> records,
               std::span<const EdgeID> turn_mapping,
               Direction &forward,
               Direction &backward,
               std::span<const Loop> loops,
               unsigned mask,
               EdgeAccumulator &out)
{
    forward.Kept.index();
    backward.Kept.index();
    std::vector<PathCost> forward_costs(forward.Kept.size()), backward_costs(backward.Kept.size());
    if (mask == 1)
    {
        std::vector<std::size_t> counts(out.shardCount());
        for (NodeID low = 0; low < topology.numNodes(); ++low)
        {
            const auto begin = topology.UpFirstOut[low];
            const auto end = topology.UpFirstOut[low + 1];
            counts[out.shardFor(topology.Order[low])] +=
                std::size_t{forward.Kept.before(end) - forward.Kept.before(begin)} +
                backward.Kept.before(end) - backward.Kept.before(begin) +
                (loops[low].Edge != SPECIAL_EDGEID);
        }
        for (std::size_t shard = 0; shard < counts.size(); ++shard)
            out.reserveFirstShard(shard, counts[shard]);
    }
    out.beginVariant();
    const auto join = [&](EdgeID first, EdgeID second)
    {
        const auto &a = backward_costs[backward.Kept.at(first)];
        const auto &b = forward_costs[forward.Kept.at(second)];
        return PathCost{a.Duration + b.Duration, a.Distance + b.Distance};
    };
    for (NodeID low = 0; low < topology.numNodes(); ++low)
    {
        const auto &loop = loops[low];
        const auto source = topology.Order[low];
        if (loop.Edge != SPECIAL_EDGEID &&
            !appendEdge(out,
                        source,
                        source,
                        metric.Forward[loop.Edge] + metric.Backward[loop.Edge],
                        topology.Order[loop.Via],
                        true,
                        join(loop.Edge, loop.Edge),
                        true,
                        mask))
            return false;
        for (auto arc = topology.UpFirstOut[low]; arc < topology.UpFirstOut[low + 1]; ++arc)
        {
            const auto high = topology.UpHead[arc];
            const auto emit = [&](const Direction &direction,
                                  std::vector<PathCost> &costs,
                                  unsigned weight,
                                  bool upward)
            {
                const auto choice = direction.Choices[arc];
                if (choice == SPECIAL_EDGEID)
                    return false;
                const bool shortcut = (choice & OriginalFlag) == 0;
                auto &cost = costs[direction.Kept.at(arc)];
                NodeID id;
                if (shortcut)
                {
                    const auto via = choice;
                    const auto x = findUpArc(topology, via, low);
                    const auto y = findUpArc(topology, via, high);
                    cost = upward ? join(x, y) : join(y, x);
                    id = topology.Order[via];
                }
                else
                {
                    const auto &data = records[arcs[choice & ~OriginalFlag].RecordIndex].data;
                    cost = {static_cast<unsigned>(data.duration), data.distance};
                    id = turn_mapping[data.turn_id];
                }
                return appendEdge(
                    out, source, topology.Order[high], weight, id, shortcut, cost, upward, mask);
            };
            if ((backward.Kept.contains(arc) &&
                 !emit(backward, backward_costs, metric.Backward[arc], false)) ||
                (forward.Kept.contains(arc) &&
                 !emit(forward, forward_costs, metric.Forward[arc], true)))
                return false;
        }
    }
    return true;
}

auto edgeKey(const FilteredEdge &edge)
{
    const auto &data = edge.data;
    return std::make_tuple(edge.source,
                           edge.target,
                           data.forward,
                           data.backward,
                           data.shortcut,
                           data.turn_id,
                           data.weight,
                           data.duration,
                           data.distance);
}

} // namespace

std::optional<ExportResult> exportNativeCH(Topology topology,
                                           const std::span<const Arc> arcs,
                                           const std::span<const extractor::EdgeBasedEdge> records,
                                           const std::span<const EdgeID> turn_mapping,
                                           const std::vector<std::vector<bool>> &filters)
{
    const auto node_count = topology.numNodes();
    if (filters.empty() || filters.size() > 8 || node_count >= OriginalFlag ||
        arcs.size() >= OriginalFlag)
        return std::nullopt;
    ExportResult result;
    EdgeAccumulator accumulator(topology.Order);
    {
        std::vector<unsigned> weights(arcs.size());
        Metric metric;
        for (unsigned f = 0; f < filters.size(); ++f)
        {
            const auto &allowed = filters[f];
            auto start = Clock::now();
            std::ranges::transform(
                arcs,
                weights.begin(),
                [&](const Arc &arc)
                {
                    const auto weight = records[arc.RecordIndex].data.weight;
                    return !allowed[arc.Source] || !allowed[arc.Target] ||
                                   weight == INVALID_EDGE_WEIGHT
                               ? Infinity
                               : static_cast<unsigned>(
                                     std::max(1, static_cast<EdgeWeight::value_type>(weight)));
                });
            {
                Direction forward(topology.numArcs()), backward(topology.numArcs());
                customizeMetric(topology, weights, metric, forward.Choices, backward.Choices);
                result.CustomizeSeconds += elapsedSeconds(start);
                start = Clock::now();
                // Preserve every finite direction for CH snapped-endpoint searches.
                for (EdgeID arc = 0; arc < topology.numArcs(); ++arc)
                {
                    if (metric.Forward[arc] != Infinity)
                        forward.Kept.keep(arc);
                    if (metric.Backward[arc] != Infinity)
                        backward.Kept.keep(arc);
                }
                const auto loops = selectLoops(topology, metric);
                if (!seedOriginals(topology,
                                   metric,
                                   weights,
                                   arcs,
                                   records,
                                   turn_mapping,
                                   forward,
                                   backward) ||
                    !emitEdges(topology,
                               metric,
                               arcs,
                               records,
                               turn_mapping,
                               forward,
                               backward,
                               loops,
                               1U << f,
                               accumulator))
                    return std::nullopt;
                result.WitnessSeconds += elapsedSeconds(start);
            }
            start = Clock::now();
            accumulator.endVariant();
            result.PackSeconds += elapsedSeconds(start);
        }
    }
    topology = {};
    const auto edge_count = accumulator.edgeCount();
    if (edge_count >= SPECIAL_EDGEID)
        return std::nullopt;
    const auto start = Clock::now();
    std::vector<QueryGraph::NodeArrayEntry> nodes;
    std::vector<QueryGraph::EdgeArrayEntry> edges;
    nodes.reserve(std::size_t{node_count} + 1);
    edges.reserve(edge_count);
    auto &edge_filter = result.Metric.edge_filter;
    edge_filter.resize(filters.size());
    for (auto &filter : edge_filter)
        filter.reserve(edge_count);
    // Each shard covers a contiguous source range. Release its merge workspace as
    // soon as the corresponding native CSR records and filter bits have been written.
    for (std::size_t i = 0; i < accumulator.shardCount(); ++i)
    {
        auto shard = accumulator.takeShard(i);
        tbb::parallel_sort(shard.begin(),
                           shard.end(),
                           [](const FilteredEdge &lhs, const FilteredEdge &rhs)
                           { return edgeKey(lhs) < edgeKey(rhs); });
        for (const auto &edge : shard)
        {
            while (nodes.size() <= edge.source)
                nodes.push_back({static_cast<EdgeID>(edges.size())});
            edges.push_back({edge.target, edge.data});
            for (unsigned f = 0; f < edge_filter.size(); ++f)
                edge_filter[f].push_back((edge.Mask & (1U << f)) != 0);
        }
    }
    BOOST_ASSERT(edges.size() == edge_count);
    nodes.resize(std::size_t{node_count} + 1, {static_cast<EdgeID>(edge_count)});
    result.Metric.graph = QueryGraph(std::move(nodes), std::move(edges));
    result.PackSeconds += elapsedSeconds(start);
    return result;
}
} // namespace osrm::contractor::cch
