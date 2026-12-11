#include "contractor/cch_edge_merge.hpp"

#include <boost/assert.hpp>

#include <algorithm>
#include <iterator>
#include <utility>

namespace osrm::contractor::cch
{

FilteredEdge::FilteredEdge(NodeID from, NodeID to, const EdgeData &data, unsigned mask)
    : QueryEdge(from, to, data), Mask(mask)
{
}

EdgeAccumulator::EdgeAccumulator(std::span<const NodeID> order)
    : m_rank(order.size(), SPECIAL_NODEID)
{
    BOOST_ASSERT(order.size() < SPECIAL_NODEID);
    constexpr std::size_t max_shards = 128;
    m_shard_width = std::max<std::size_t>(1, (order.size() + max_shards - 1) / max_shards);
    m_shards.resize((order.size() + m_shard_width - 1) / m_shard_width);
    for (std::size_t rank = 0; rank < order.size(); ++rank)
    {
        BOOST_ASSERT(order[rank] < m_rank.size());
        BOOST_ASSERT(m_rank[order[rank]] == SPECIAL_NODEID);
        m_rank[order[rank]] = static_cast<NodeID>(rank);
    }
}

EdgeAccumulator::StructuralKey EdgeAccumulator::structuralKey(const FilteredEdge &edge) const
{
    BOOST_ASSERT(edge.source < m_rank.size());
    BOOST_ASSERT(edge.target < m_rank.size());
    return {m_rank[edge.source], m_rank[edge.target], static_cast<bool>(edge.data.forward)};
}

void EdgeAccumulator::beginVariant()
{
    BOOST_ASSERT(!m_active);
    BOOST_ASSERT(!m_handoff);
    for (auto &shard : m_shards)
    {
        BOOST_ASSERT(shard.Delta.empty());
        shard.Cursor = 0;
    }
    m_active = true;
    m_previous.reset();
}

void EdgeAccumulator::add(const FilteredEdge &edge)
{
    BOOST_ASSERT(m_active);
    const auto key = structuralKey(edge);
    BOOST_ASSERT(!m_previous || *m_previous < key);
    m_previous = key;
    auto &shard = m_shards[shardFor(edge.source)];
    if (m_first_variant)
    {
        shard.Edges.push_back(edge);
        return;
    }

    while (shard.Cursor < shard.Edges.size() && structuralKey(shard.Edges[shard.Cursor]) < key)
        ++shard.Cursor;
    // Older variants may have distinct payloads for this structural key.
    while (shard.Cursor < shard.Edges.size() && structuralKey(shard.Edges[shard.Cursor]) == key)
    {
        auto &retained = shard.Edges[shard.Cursor++];
        if (static_cast<const QueryEdge &>(retained) == static_cast<const QueryEdge &>(edge))
        {
            retained.Mask |= edge.Mask;
            return;
        }
    }
    shard.Delta.push_back(edge);
}

void EdgeAccumulator::endVariant()
{
    BOOST_ASSERT(m_active);
    for (auto &shard : m_shards)
    {
        if (shard.Delta.empty())
            continue;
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
                       [this](const FilteredEdge &lhs, const FilteredEdge &rhs)
                       { return structuralKey(lhs) < structuralKey(rhs); });
            shard.Edges.swap(merged);
        }
        std::vector<FilteredEdge>().swap(shard.Delta);
    }
    m_first_variant = false;
    m_active = false;
}

std::size_t EdgeAccumulator::edgeCount() const
{
    BOOST_ASSERT(!m_active);
    std::size_t count = 0;
    for (const auto &shard : m_shards)
        count += shard.Edges.size();
    return count;
}

std::size_t EdgeAccumulator::shardCount() const { return m_shards.size(); }

std::size_t EdgeAccumulator::shardFor(NodeID source) const
{
    BOOST_ASSERT(source < m_rank.size());
    return static_cast<std::size_t>(source) / m_shard_width;
}

void EdgeAccumulator::reserveFirstShard(std::size_t shard, std::size_t count)
{
    BOOST_ASSERT(m_first_variant);
    BOOST_ASSERT(!m_active);
    BOOST_ASSERT(!m_handoff);
    BOOST_ASSERT(shard < m_shards.size());
    m_shards[shard].Edges.reserve(count);
}

std::vector<FilteredEdge> EdgeAccumulator::takeShard(std::size_t i)
{
    BOOST_ASSERT(!m_active);
    BOOST_ASSERT(i < m_shards.size());
    m_handoff = true;
    return std::exchange(m_shards[i].Edges, {});
}

} // namespace osrm::contractor::cch
