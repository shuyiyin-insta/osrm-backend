#ifndef OSRM_CONTRACTOR_CCH_EDGE_MERGE_HPP
#define OSRM_CONTRACTOR_CCH_EDGE_MERGE_HPP

#include "contractor/query_edge.hpp"

#include <cstddef>
#include <optional>
#include <span>
#include <tuple>
#include <vector>

namespace osrm::contractor::cch
{

struct FilteredEdge : QueryEdge
{
    FilteredEdge(NodeID from, NodeID to, const EdgeData &data, unsigned mask);
    unsigned Mask;
};

class EdgeAccumulator
{
  public:
    explicit EdgeAccumulator(std::span<const NodeID> order);
    void beginVariant();
    void add(const FilteredEdge &edge);
    void endVariant();
    std::size_t edgeCount() const;
    std::size_t shardCount() const;
    std::size_t shardFor(NodeID source) const;
    void reserveFirstShard(std::size_t shard, std::size_t count);
    // Destructive, terminal handoff; each shard can be released independently.
    std::vector<FilteredEdge> takeShard(std::size_t i);

  private:
    using StructuralKey = std::tuple<NodeID, NodeID, bool>;
    StructuralKey structuralKey(const FilteredEdge &edge) const;

    struct Shard
    {
        std::vector<FilteredEdge> Edges;
        std::vector<FilteredEdge> Delta;
        std::size_t Cursor = 0;
    };

    std::vector<NodeID> m_rank;
    std::vector<Shard> m_shards;
    std::size_t m_shard_width = 1;
    std::optional<StructuralKey> m_previous;
    bool m_first_variant = true;
    bool m_active = false;
    bool m_handoff = false;
};

} // namespace osrm::contractor::cch

#endif
