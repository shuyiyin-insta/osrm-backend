#ifndef OSRM_CONTRACTOR_GPU_STAGING_GRAPH_HPP
#define OSRM_CONTRACTOR_GPU_STAGING_GRAPH_HPP

#include "contractor/contractor_graph.hpp"

#include "util/exception.hpp"
#include "util/integer_range.hpp"
#include "util/typedefs.hpp"

#include <boost/assert.hpp>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace osrm::contractor::gpu
{
// Host-only CSR for GPU staging and filtering, not CPU contraction or search.
class StagingGraph
{
  public:
    using NodeIterator = NodeID;
    using EdgeIterator = std::uint32_t;
    using EdgeData = ContractorEdgeData;
    using EdgeRange = util::range<EdgeIterator>;

    StagingGraph() = default;

    explicit StagingGraph(const ContractorGraph &graph)
    {
        const auto node_count = graph.GetNumberOfNodes();
        checkNodeCount(node_count);
        if (node_count == 0)
            return;

        m_row_offsets.resize(static_cast<std::size_t>(node_count) + 1);
        std::uint64_t edge_count = 0;
        for (NodeID node = 0; node < node_count; ++node)
        {
            m_row_offsets[node] = static_cast<EdgeIterator>(edge_count);
            // Filtered DynamicGraphs can report a stale edge count; use live rows only.
            edge_count += graph.GetAdjacentEdgeRange(node).size();
            checkEdgeCount(edge_count);
        }
        m_row_offsets.back() = static_cast<EdgeIterator>(edge_count);
        m_edges.reserve(static_cast<std::size_t>(edge_count));
        for (NodeID node = 0; node < node_count; ++node)
        {
            for (const auto edge : graph.GetAdjacentEdgeRange(node))
            {
                const auto target = graph.GetTarget(edge);
                checkEndpoints(node, target, node_count);
                m_edges.push_back({target, graph.GetEdgeData(edge)});
            }
        }
    }

    StagingGraph(NodeID node_count, const std::vector<ContractorEdge> &sorted_records)
    {
        checkNodeCount(node_count);
        checkEdgeCount(sorted_records.size());
        for (std::size_t index = 0; index < sorted_records.size(); ++index)
        {
            const auto &record = sorted_records[index];
            checkEndpoints(record.source, record.target, node_count);
            if (index != 0 && record < sorted_records[index - 1])
                throw util::exception("GPU staging records must be sorted by source and target");
        }
        if (node_count == 0)
            return;

        m_row_offsets.resize(static_cast<std::size_t>(node_count) + 1);
        m_edges.reserve(sorted_records.size());
        std::size_t index = 0;
        for (NodeID node = 0; node < node_count; ++node)
        {
            m_row_offsets[node] = static_cast<EdgeIterator>(index);
            while (index < sorted_records.size() && sorted_records[index].source == node)
            {
                const auto &record = sorted_records[index++];
                m_edges.push_back({record.target, record.data});
            }
        }
        m_row_offsets.back() = static_cast<EdgeIterator>(m_edges.size());
    }

    NodeID GetNumberOfNodes() const
    { return m_row_offsets.empty() ? 0 : static_cast<NodeID>(m_row_offsets.size() - 1); }

    EdgeIterator GetNumberOfEdges() const { return static_cast<EdgeIterator>(m_edges.size()); }

    std::size_t GetEdgeCapacity() const { return m_edges.size(); }

    EdgeRange GetAdjacentEdgeRange(NodeID node) const
    {
        BOOST_ASSERT(node < GetNumberOfNodes());
        return util::irange(m_row_offsets[node], m_row_offsets[static_cast<std::size_t>(node) + 1]);
    }

    NodeID GetTarget(EdgeIterator edge) const
    {
        BOOST_ASSERT(edge < m_edges.size());
        return m_edges[edge].Target;
    }

    const EdgeData &GetEdgeData(EdgeIterator edge) const
    {
        BOOST_ASSERT(edge < m_edges.size());
        return m_edges[edge].Data;
    }

    template <typename Predicate> StagingGraph Filter(Predicate filter) const
    {
        StagingGraph result;
        const auto node_count = GetNumberOfNodes();
        if (node_count == 0)
            return result;

        result.m_row_offsets.resize(m_row_offsets.size());
        result.m_edges.reserve(m_edges.size());
        for (NodeID node = 0; node < node_count; ++node)
        {
            result.m_row_offsets[node] = static_cast<EdgeIterator>(result.m_edges.size());
            if (filter(node))
            {
                for (const auto edge : GetAdjacentEdgeRange(node))
                {
                    if (filter(m_edges[edge].Target))
                        result.m_edges.push_back(m_edges[edge]);
                }
            }
        }
        result.m_row_offsets.back() = static_cast<EdgeIterator>(result.m_edges.size());
        return result;
    }

  private:
    struct Edge
    {
        NodeID Target;
        ContractorEdgeData Data;
    };

    static constexpr std::uint64_t m_edge_list_limit = std::numeric_limits<EdgeIterator>::max();

    static void checkNodeCount(NodeID node_count)
    {
        if (node_count > static_cast<NodeID>(std::numeric_limits<std::int32_t>::max()))
            throw util::exception("GPU staging node count exceeds the native GPU node limit");
    }

    static void checkEdgeCount(std::uint64_t edge_count)
    {
        if (edge_count >= m_edge_list_limit)
            throw util::exception("GPU staging edge count exceeds the native edge index limit");
    }

    static void checkEndpoints(NodeID source, NodeID target, NodeID node_count)
    {
        if (source >= node_count || target >= node_count)
            throw util::exception("GPU staging edge endpoint is outside the node range");
    }

    std::vector<EdgeIterator> m_row_offsets;
    std::vector<Edge> m_edges;
};
} // namespace osrm::contractor::gpu

#endif // OSRM_CONTRACTOR_GPU_STAGING_GRAPH_HPP
