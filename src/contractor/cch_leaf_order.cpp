#include "contractor/cch_leaf_order.hpp"
#include "contractor/cch_graph.hpp"

#include <boost/assert.hpp>

#include <algorithm>
#include <cstddef>
#include <limits>
#include <vector>

namespace osrm::contractor::cch
{
namespace
{
struct DirectedCSR
{
    std::vector<std::size_t> First;
    std::vector<NodeID> Head;
};

bool buildDirectedCSR(const std::size_t count,
                      const std::span<const Arc> arcs,
                      const bool reverse,
                      DirectedCSR &graph)
{
    graph.First.assign(count + 1, 0);
    for (const auto &arc : arcs)
        if (arc.Source != arc.Target)
            ++graph.First[(reverse ? arc.Target : arc.Source) + 1];
    for (std::size_t node = 0; node < count; ++node)
    {
        if (graph.First[node + 1] > std::numeric_limits<std::size_t>::max() - graph.First[node])
            return false;
        graph.First[node + 1] += graph.First[node];
    }
    if (graph.First.back() > graph.Head.max_size())
        return false;
    graph.Head.resize(graph.First.back());
    {
        auto cursor = graph.First;
        for (const auto &arc : arcs)
            if (arc.Source != arc.Target)
                graph.Head[cursor[reverse ? arc.Target : arc.Source]++] =
                    reverse ? arc.Source : arc.Target;
    }
    std::size_t compact_end = 0;
    for (std::size_t node = 0; node < count; ++node)
    {
        const auto begin = graph.Head.begin() + graph.First[node];
        const auto end = graph.Head.begin() + graph.First[node + 1];
        std::sort(begin, end);
        const auto unique_end = std::unique(begin, end);
        graph.First[node] = compact_end;
        for (auto iter = begin; iter != unique_end; ++iter)
            graph.Head[compact_end++] = *iter;
    }
    graph.First[count] = compact_end;
    graph.Head.resize(compact_end);
    return true;
}

bool refineDirectedRun(const std::span<const NodeID> original,
                       const std::size_t start,
                       const std::span<const std::size_t> rank,
                       const DirectedCSR &incoming,
                       const DirectedCSR &outgoing,
                       std::vector<NodeID> &refined)
{
    constexpr std::size_t max_entries = 16384;
    constexpr std::size_t max_work = 1000000;
    const auto size = original.size();
    const auto end = start + size;
    std::size_t work = 0;
    std::size_t entries = 0;
    const auto charge = [&](const std::size_t cost)
    {
        if (cost > max_work - work)
            return false;
        work += cost;
        return true;
    };
    const auto interior = [&](const NodeID node)
    { return rank[node] >= start && rank[node] < end; };
    std::vector<std::vector<NodeID>> in(size), out(size);
    std::vector<bool> removed(size, false);
    for (std::size_t index = 0; index < size; ++index)
    {
        const auto current = original[index];
        const auto load = [&](const DirectedCSR &graph, std::vector<NodeID> &row)
        {
            const auto degree = graph.First[current + 1] - graph.First[current];
            if (degree > max_entries - entries || !charge(degree))
                return false;
            entries += degree;
            for (auto edge = graph.First[current]; edge < graph.First[current + 1]; ++edge)
            {
                const auto neighbor = graph.Head[edge];
                // Earlier external vertices could have introduced fill absent from the CSR.
                if (rank[neighbor] < start)
                    return false;
                row.push_back(neighbor);
            }
            return true;
        };
        if (!load(incoming, in[index]) || !load(outgoing, out[index]))
            return false;
    }
    const auto exists = [&](const NodeID source, const NodeID target)
    {
        BOOST_ASSERT(interior(source) || interior(target));
        const auto &row = interior(source) ? out[rank[source] - start] : in[rank[target] - start];
        const auto neighbor = interior(source) ? target : source;
        return std::binary_search(row.begin(), row.end(), neighbor);
    };
    // Charge binary searches and sorted-vector shifts by their row length, conservatively.
    const auto lookup_cost = [&](const NodeID source, const NodeID target)
    {
        return (interior(source) ? out[rank[source] - start].size()
                                 : in[rank[target] - start].size()) +
               1;
    };
    const auto insert = [&](std::vector<NodeID> &row, const NodeID neighbor)
    {
        if (!charge(row.size() + 1))
            return false;
        const auto position = std::lower_bound(row.begin(), row.end(), neighbor);
        if (position == row.end() || *position != neighbor)
        {
            if (entries == max_entries)
                return false;
            row.insert(position, neighbor);
            ++entries;
        }
        return true;
    };
    while (refined.size() < size)
    {
        if (!charge(size))
            return false;
        auto selected = size;
        auto best_fill = std::numeric_limits<std::size_t>::max();
        auto best_degree = std::numeric_limits<std::size_t>::max();
        for (std::size_t index = 0; index < size; ++index)
        {
            if (removed[index])
                continue;
            std::size_t fill = 0;
            for (const auto source : in[index])
                for (const auto target : out[index])
                {
                    if (!charge(1))
                        return false;
                    if (source == target || (!interior(source) && !interior(target)))
                        continue;
                    if (!charge(lookup_cost(source, target)))
                        return false;
                    if (!exists(source, target))
                        ++fill;
                }
            const auto degree = in[index].size() + out[index].size();
            if (selected == size || fill < best_fill ||
                (fill == best_fill &&
                 (degree < best_degree ||
                  (degree == best_degree && original[index] < original[selected]))))
            {
                selected = index;
                best_fill = fill;
                best_degree = degree;
            }
        }
        BOOST_ASSERT(selected < size);
        const auto current = original[selected];
        for (const auto source : in[selected])
            for (const auto target : out[selected])
            {
                if (!charge(1))
                    return false;
                if (source == target || (!interior(source) && !interior(target)))
                    continue;
                if (interior(source) && !insert(out[rank[source] - start], target))
                    return false;
                if (interior(target) && !insert(in[rank[target] - start], source))
                    return false;
            }
        const auto erase = [&](std::vector<NodeID> &row)
        {
            if (!charge(row.size() + 1))
                return false;
            const auto position = std::lower_bound(row.begin(), row.end(), current);
            BOOST_ASSERT(position != row.end() && *position == current);
            row.erase(position);
            --entries;
            return true;
        };
        for (const auto source : in[selected])
            if (interior(source) && !erase(out[rank[source] - start]))
                return false;
        for (const auto target : out[selected])
            if (interior(target) && !erase(in[rank[target] - start]))
                return false;
        entries -= in[selected].size() + out[selected].size();
        in[selected].clear();
        out[selected].clear();
        removed[selected] = true;
        refined.push_back(current);
    }
    return true;
}
} // namespace

void refineDirectedLeafOrder(std::vector<NodeID> &order,
                             const std::span<const BisectionID> bucket,
                             const std::span<const std::uint8_t> depth,
                             const std::span<const Arc> arcs)
{
    constexpr std::size_t min_leaf_size = 4;
    constexpr std::size_t max_leaf_size = 256;
    constexpr auto leaf_depth = std::numeric_limits<BisectionID>::digits;
    const auto count = order.size();
    if (bucket.size() != count || depth.size() != count || count >= SPECIAL_NODEID)
    {
        BOOST_ASSERT(false);
        return;
    }
    std::vector<std::size_t> rank(count, count);
    for (std::size_t index = 0; index < count; ++index)
    {
        if (order[index] >= count || rank[order[index]] != count)
        {
            BOOST_ASSERT(false);
            return;
        }
        rank[order[index]] = index;
    }
    for (const auto &arc : arcs)
        if (arc.Source >= count || arc.Target >= count)
        {
            BOOST_ASSERT(false);
            return;
        }
    DirectedCSR incoming, outgoing;
    if (!buildDirectedCSR(count, arcs, true, incoming) ||
        !buildDirectedCSR(count, arcs, false, outgoing))
    {
        BOOST_ASSERT(false);
        return;
    }
    for (std::size_t start = 0; start < count;)
    {
        const auto node = order[start];
        if (depth[node] != leaf_depth)
        {
            ++start;
            continue;
        }
        auto end = start + 1;
        while (end < count && depth[order[end]] == leaf_depth && bucket[order[end]] == bucket[node])
            ++end;
        const auto size = end - start;
        if (size >= min_leaf_size && size <= max_leaf_size)
        {
            std::vector<NodeID> refined;
            refined.reserve(size);
            if (refineDirectedRun(std::span<const NodeID>(order).subspan(start, size),
                                  start,
                                  rank,
                                  incoming,
                                  outgoing,
                                  refined))
                std::copy(refined.begin(), refined.end(), order.begin() + start);
        }
        start = end;
    }
}

} // namespace osrm::contractor::cch
