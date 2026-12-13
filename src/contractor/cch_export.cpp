#include "contractor/cch_export.hpp"

#include "contractor/query_edge.hpp"

#include <tbb/enumerable_thread_specific.h>
#include <tbb/parallel_for.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <span>
#include <tuple>
#include <utility>
#include <vector>

namespace osrm::contractor::cch
{
namespace
{
using Clock = std::chrono::steady_clock;
constexpr unsigned OriginalFlag = 1U << 31;
constexpr unsigned DurationLimit = 1U << 29; // Signed 30-bit field in native CH.

struct FilteredEdge : QueryEdge
{
    FilteredEdge(NodeID source, NodeID target, const EdgeData &data, unsigned mask)
        : QueryEdge(source, target, data), Mask(mask)
    {
    }
    unsigned Mask;
};

struct Loop
{
    EdgeID Edge = SPECIAL_EDGEID;
    NodeID Via = SPECIAL_NODEID;
};

double elapsedSeconds(Clock::time_point start)
{ return std::chrono::duration<double>(Clock::now() - start).count(); }

unsigned addWeights(const unsigned first, const unsigned second)
{ return std::min(Infinity, first + second); }

struct SubtreePartition
{
    // Independent maximal subtrees; each list is in ascending rank order.
    std::vector<std::vector<NodeID>> Subtrees;
    // Remaining top separator nodes in ascending rank order
    std::vector<NodeID> TopNodes;
};

SubtreePartition partitionEliminationTree(const Topology &topology)
{
    const NodeID n = topology.numNodes();
    std::vector<NodeID> parent(n, SPECIAL_NODEID);
    std::vector<std::uint32_t> subtree_sz(n, 1);
    for (NodeID r = 0; r < n; ++r)
    {
        if (topology.UpFirstOut[r] < topology.UpFirstOut[r + 1])
        {
            const NodeID p = topology.UpHead[topology.UpFirstOut[r]];
            parent[r] = p;
            subtree_sz[p] += subtree_sz[r];
        }
    }

    const std::uint32_t threshold = std::max<std::uint32_t>(4096U, n / 48U);
    // A node r is a "top" node if subtree_sz[r] > threshold.
    // A non-top child of a top node (or a root) starts an independent subtree.
    std::vector<std::int32_t> bucket_of(n, -1);
    SubtreePartition part;
    for (NodeID r = n; r-- > 0;)
    {
        if (subtree_sz[r] > threshold)
            continue;
        const NodeID p = parent[r];
        if (p == SPECIAL_NODEID || subtree_sz[p] > threshold)
        {
            bucket_of[r] = static_cast<std::int32_t>(part.Subtrees.size());
            part.Subtrees.emplace_back();
            part.Subtrees.back().reserve(subtree_sz[r]);
        }
        else
        {
            bucket_of[r] = bucket_of[p];
        }
    }

    // Populate in strictly ascending rank order so every subtree & top list respects exact
    // bottom-up order!
    for (NodeID r = 0; r < n; ++r)
    {
        const auto b = bucket_of[r];
        if (b >= 0)
            part.Subtrees[static_cast<std::size_t>(b)].push_back(r);
        else
            part.TopNodes.push_back(r);
    }
    return part;
}

struct FullMetric
{
    std::vector<unsigned> FwdWeight, BwdWeight;
    std::vector<unsigned> FwdDur, BwdDur;
    std::vector<EdgeDistance> FwdDist, BwdDist;
    std::vector<EdgeID> FwdChoice, BwdChoice;

    void reset(EdgeID m)
    {
        FwdWeight.assign(m, Infinity);
        BwdWeight.assign(m, Infinity);
        FwdDur.assign(m, 0);
        BwdDur.assign(m, 0);
        FwdDist.assign(m, EdgeDistance{0});
        BwdDist.assign(m, EdgeDistance{0});
        FwdChoice.assign(m, SPECIAL_EDGEID);
        BwdChoice.assign(m, SPECIAL_EDGEID);
    }
};

// Customize weights and carry the selected witness and its costs in the same pass.
bool customizeWithCost(const Topology &topology,
                       const SubtreePartition &part,
                       const std::span<const Arc> arcs,
                       const std::span<const extractor::EdgeBasedEdge> records,
                       const std::span<const EdgeID> turn_mapping,
                       const std::vector<bool> &allowed,
                       FullMetric &m)
{
    const EdgeID num_arcs = topology.numArcs();
    const NodeID n = topology.numNodes();
    m.reset(num_arcs);

    // Seed direct original arcs using exact same tie-break key as seedOriginals() in
    // cch_export.cpp: (weight, duration, distance, mapped turn ID).
    for (EdgeID i = 0; i < arcs.size(); ++i)
    {
        const auto arc_idx = topology.InputToUp[i];
        if (arc_idx == SPECIAL_EDGEID)
            continue;
        const auto &arc = arcs[i];
        const auto &data = records[arc.RecordIndex].data;
        if (!allowed[arc.Source] || !allowed[arc.Target] || data.weight == INVALID_EDGE_WEIGHT)
            continue;
        const unsigned w =
            static_cast<unsigned>(std::max(1, static_cast<EdgeWeight::value_type>(data.weight)));
        if (data.turn_id >= turn_mapping.size() || data.duration < 0 ||
            !std::isfinite(static_cast<EdgeDistance::value_type>(data.distance)))
            return false;
        const unsigned dur = static_cast<unsigned>(data.duration);
        const EdgeDistance dist = data.distance;
        const EdgeID mapped_turn = turn_mapping[data.turn_id];
        if (mapped_turn >= OriginalFlag)
            return false;

        const bool upward = topology.InputIsUpward[i];
        auto &mw = upward ? m.FwdWeight[arc_idx] : m.BwdWeight[arc_idx];
        auto &md = upward ? m.FwdDur[arc_idx] : m.BwdDur[arc_idx];
        auto &mm = upward ? m.FwdDist[arc_idx] : m.BwdDist[arc_idx];
        auto &mc = upward ? m.FwdChoice[arc_idx] : m.BwdChoice[arc_idx];

        if (w < mw || (w == mw && std::make_tuple(dur, dist, mapped_turn) <
                                      std::make_tuple(md, mm, mc & ~OriginalFlag)))
        {
            mw = w;
            md = dur;
            mm = dist;
            mc = mapped_turn | OriginalFlag;
        }
    }

    auto processNode = [&](NodeID middle, std::vector<EdgeID> &arc_by_head)
    {
        const auto row_begin = topology.UpFirstOut[middle];
        const auto row_end = topology.UpFirstOut[middle + 1];
        if (row_begin == row_end)
            return;
        for (EdgeID parent = row_begin; parent < row_end; ++parent)
            arc_by_head[topology.UpHead[parent]] = parent;

        for (auto down = topology.DownFirstOut[middle]; down < topology.DownFirstOut[middle + 1];
             ++down)
        {
            const auto first = topology.DownToUp[down];
            const auto fwd_first = m.FwdWeight[first];
            const auto bwd_first = m.BwdWeight[first];
            if (fwd_first == Infinity && bwd_first == Infinity)
                continue;
            const auto lower = topology.DownHead[down];
            const auto end = topology.UpFirstOut[lower + 1];
            const auto bwd_first_dur = m.BwdDur[first];
            const auto bwd_first_dist = m.BwdDist[first];
            const auto fwd_first_dur = m.FwdDur[first];
            const auto fwd_first_dist = m.FwdDist[first];

            for (EdgeID second = first + 1; second < end; ++second)
            {
                const auto parent = arc_by_head[topology.UpHead[second]];
                const auto forward = addWeights(bwd_first, m.FwdWeight[second]);
                if (forward < m.FwdWeight[parent])
                {
                    m.FwdWeight[parent] = forward;
                    m.FwdDur[parent] = std::min(DurationLimit, bwd_first_dur + m.FwdDur[second]);
                    m.FwdDist[parent] = bwd_first_dist + m.FwdDist[second];
                    m.FwdChoice[parent] = lower;
                }
                const auto backward = addWeights(m.BwdWeight[second], fwd_first);
                if (backward < m.BwdWeight[parent])
                {
                    m.BwdWeight[parent] = backward;
                    m.BwdDur[parent] = std::min(DurationLimit, m.BwdDur[second] + fwd_first_dur);
                    m.BwdDist[parent] = m.BwdDist[second] + fwd_first_dist;
                    m.BwdChoice[parent] = lower;
                }
            }
        }
    };

    // Process disjoint subtrees before their shared ancestors.
    tbb::enumerable_thread_specific<std::vector<EdgeID>> tls_lookup(
        [&]() { return std::vector<EdgeID>(n, SPECIAL_EDGEID); });

    tbb::parallel_for(tbb::blocked_range<std::size_t>(0, part.Subtrees.size(), 1),
                      [&](const auto &range)
                      {
                          auto &arc_by_head = tls_lookup.local();
                          for (std::size_t idx = range.begin(); idx < range.end(); ++idx)
                          {
                              for (const NodeID middle : part.Subtrees[idx])
                                  processNode(middle, arc_by_head);
                          }
                      });

    // Serial top separator nodes in ascending rank order
    auto &top_lookup = tls_lookup.local();
    for (const NodeID middle : part.TopNodes)
        processNode(middle, top_lookup);

    return true;
}

std::vector<Loop> selectLoopsParallel(const Topology &topology, const FullMetric &m)
{
    const NodeID n = topology.numNodes();
    std::vector<Loop> loops(n);
    tbb::parallel_for(
        tbb::blocked_range<NodeID>(0, n, 4096),
        [&](const auto &range)
        {
            for (NodeID high = range.begin(); high < range.end(); ++high)
            {
                Loop best;
                unsigned best_w = Infinity;
                // Lower ranks come first, preserving the loop tie-break.
                for (auto d = topology.DownFirstOut[high]; d < topology.DownFirstOut[high + 1]; ++d)
                {
                    const EdgeID arc = topology.DownToUp[d];
                    const unsigned fw = m.FwdWeight[arc];
                    const unsigned bw = m.BwdWeight[arc];
                    if (fw == Infinity || bw == Infinity)
                        continue;
                    const unsigned w = fw + bw;
                    if (w < best_w)
                    {
                        best_w = w;
                        best = {arc, topology.DownHead[d]};
                    }
                }
                loops[high] = best;
            }
        });
    return loops;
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

struct ShardData
{
    std::vector<NodeID>
        Ranks; // low ranks belonging to this source-ID shard, in ascending rank order
    std::vector<FilteredEdge> Edges;
    std::vector<FilteredEdge> Delta;
};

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
    const auto part = partitionEliminationTree(topology);

    // Assign source-ID shards in ascending rank order.
    constexpr std::size_t max_shards = 128;
    const std::size_t shard_width =
        std::max<std::size_t>(1, (node_count + max_shards - 1) / max_shards);
    const std::size_t num_shards = (node_count + shard_width - 1) / shard_width;

    std::vector<NodeID> rank_of(node_count, SPECIAL_NODEID);
    std::vector<ShardData> shards(num_shards);
    for (NodeID low = 0; low < node_count; ++low)
    {
        const NodeID orig = topology.Order[low];
        rank_of[orig] = low;
        shards[orig / shard_width].Ranks.push_back(low);
    }

    const auto structuralKey = [&](const FilteredEdge &edge)
    {
        return std::make_tuple(
            rank_of[edge.source], rank_of[edge.target], static_cast<bool>(edge.data.forward));
    };

    {
        FullMetric metric;
        for (unsigned f = 0; f < filters.size(); ++f)
        {
            const unsigned mask = 1U << f;
            auto start = Clock::now();
            if (!customizeWithCost(topology, part, arcs, records, turn_mapping, filters[f], metric))
                return std::nullopt;
            result.CustomizeSeconds += elapsedSeconds(start);

            start = Clock::now();
            const auto loops = selectLoopsParallel(topology, metric);

            std::atomic<bool> ok{true};
            tbb::parallel_for(
                tbb::blocked_range<std::size_t>(0, num_shards, 1),
                [&](const auto &range)
                {
                    for (std::size_t si = range.begin(); si < range.end(); ++si)
                    {
                        auto &shard = shards[si];
                        const bool first_variant = (f == 0);
                        if (first_variant)
                        {
                            std::size_t est = 0;
                            for (const NodeID low : shard.Ranks)
                            {
                                est += (loops[low].Edge != SPECIAL_EDGEID);
                                for (auto a = topology.UpFirstOut[low];
                                     a < topology.UpFirstOut[low + 1];
                                     ++a)
                                    est += (metric.FwdWeight[a] != Infinity) +
                                           (metric.BwdWeight[a] != Infinity);
                            }
                            shard.Edges.reserve(est);
                        }

                        std::size_t cursor = 0;
                        auto emitOne = [&](NodeID source,
                                           NodeID target,
                                           unsigned weight,
                                           NodeID id,
                                           bool shortcut,
                                           unsigned duration,
                                           EdgeDistance distance,
                                           bool forward) -> bool
                        {
                            if (id >= OriginalFlag || duration >= DurationLimit ||
                                !std::isfinite(static_cast<EdgeDistance::value_type>(distance)))
                                return false;
                            FilteredEdge fe{
                                source,
                                target,
                                QueryEdge::EdgeData{
                                    id,
                                    shortcut,
                                    EdgeWeight{static_cast<EdgeWeight::value_type>(weight)},
                                    EdgeDuration{static_cast<EdgeDuration::value_type>(duration)},
                                    distance,
                                    forward,
                                    !forward},
                                mask};
                            if (first_variant)
                            {
                                shard.Edges.push_back(fe);
                                return true;
                            }
                            const auto key = structuralKey(fe);
                            while (cursor < shard.Edges.size() &&
                                   structuralKey(shard.Edges[cursor]) < key)
                                ++cursor;
                            while (cursor < shard.Edges.size() &&
                                   structuralKey(shard.Edges[cursor]) == key)
                            {
                                auto &retained = shard.Edges[cursor++];
                                if (static_cast<const QueryEdge &>(retained) ==
                                    static_cast<const QueryEdge &>(fe))
                                {
                                    retained.Mask |= mask;
                                    return true;
                                }
                            }
                            shard.Delta.push_back(fe);
                            return true;
                        };

                        for (const NodeID low : shard.Ranks)
                        {
                            const NodeID source = topology.Order[low];
                            const auto &loop = loops[low];
                            if (loop.Edge != SPECIAL_EDGEID)
                            {
                                const unsigned lw =
                                    metric.FwdWeight[loop.Edge] + metric.BwdWeight[loop.Edge];
                                const unsigned ld =
                                    metric.BwdDur[loop.Edge] + metric.FwdDur[loop.Edge];
                                const EdgeDistance lm =
                                    metric.BwdDist[loop.Edge] + metric.FwdDist[loop.Edge];
                                if (!emitOne(source,
                                             source,
                                             lw,
                                             topology.Order[loop.Via],
                                             true,
                                             ld,
                                             lm,
                                             true))
                                {
                                    ok.store(false, std::memory_order_relaxed);
                                    return;
                                }
                            }
                            for (auto arc = topology.UpFirstOut[low];
                                 arc < topology.UpFirstOut[low + 1];
                                 ++arc)
                            {
                                const NodeID target = topology.Order[topology.UpHead[arc]];
                                if (metric.BwdWeight[arc] != Infinity)
                                {
                                    const auto ch = metric.BwdChoice[arc];
                                    const bool sc = (ch & OriginalFlag) == 0;
                                    const NodeID id =
                                        sc ? topology.Order[ch] : (ch & ~OriginalFlag);
                                    if (!emitOne(source,
                                                 target,
                                                 metric.BwdWeight[arc],
                                                 id,
                                                 sc,
                                                 metric.BwdDur[arc],
                                                 metric.BwdDist[arc],
                                                 false))
                                    {
                                        ok.store(false, std::memory_order_relaxed);
                                        return;
                                    }
                                }
                                if (metric.FwdWeight[arc] != Infinity)
                                {
                                    const auto ch = metric.FwdChoice[arc];
                                    const bool sc = (ch & OriginalFlag) == 0;
                                    const NodeID id =
                                        sc ? topology.Order[ch] : (ch & ~OriginalFlag);
                                    if (!emitOne(source,
                                                 target,
                                                 metric.FwdWeight[arc],
                                                 id,
                                                 sc,
                                                 metric.FwdDur[arc],
                                                 metric.FwdDist[arc],
                                                 true))
                                    {
                                        ok.store(false, std::memory_order_relaxed);
                                        return;
                                    }
                                }
                            }
                        }

                        if (!shard.Delta.empty())
                        {
                            if (shard.Edges.empty())
                            {
                                shard.Edges = std::move(shard.Delta);
                            }
                            else
                            {
                                std::vector<FilteredEdge> merged;
                                merged.reserve(shard.Edges.size() + shard.Delta.size());
                                std::merge(std::make_move_iterator(shard.Edges.begin()),
                                           std::make_move_iterator(shard.Edges.end()),
                                           std::make_move_iterator(shard.Delta.begin()),
                                           std::make_move_iterator(shard.Delta.end()),
                                           std::back_inserter(merged),
                                           [&](const FilteredEdge &lhs, const FilteredEdge &rhs)
                                           { return structuralKey(lhs) < structuralKey(rhs); });
                                shard.Edges.swap(merged);
                            }
                            std::vector<FilteredEdge>().swap(shard.Delta);
                        }
                    }
                });
            if (!ok.load())
                return std::nullopt;
            result.WitnessSeconds += elapsedSeconds(start);
        }
    }

    topology = {};
    std::vector<NodeID>().swap(rank_of);

    std::size_t edge_count = 0;
    for (const auto &shard : shards)
        edge_count += shard.Edges.size();
    if (edge_count >= SPECIAL_EDGEID)
        return std::nullopt;

    const auto start = Clock::now();
    // Sort all 128 shards in parallel
    tbb::parallel_for(tbb::blocked_range<std::size_t>(0, num_shards, 1),
                      [&](const auto &range)
                      {
                          for (std::size_t i = range.begin(); i < range.end(); ++i)
                          {
                              std::vector<NodeID>().swap(shards[i].Ranks);
                              std::sort(shards[i].Edges.begin(),
                                        shards[i].Edges.end(),
                                        [](const FilteredEdge &lhs, const FilteredEdge &rhs)
                                        { return edgeKey(lhs) < edgeKey(rhs); });
                          }
                      });

    std::vector<QueryGraph::NodeArrayEntry> nodes;
    std::vector<QueryGraph::EdgeArrayEntry> edges;
    nodes.reserve(std::size_t{node_count} + 1);
    edges.reserve(edge_count);
    auto &edge_filter = result.Metric.edge_filter;
    edge_filter.resize(filters.size());
    for (auto &filter : edge_filter)
        filter.reserve(edge_count);

    for (std::size_t i = 0; i < num_shards; ++i)
    {
        auto shard = std::exchange(shards[i].Edges, {});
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
