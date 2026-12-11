#include "contractor/cch_order.hpp"
#include "contractor/cch_graph.hpp"
#include "contractor/cch_leaf_order.hpp"

#include "extractor/compressed_node_based_graph_edge.hpp"
#include "extractor/files.hpp"
#include "extractor/nbg_to_ebg.hpp"
#include "partitioner/bisection_graph.hpp"
#include "partitioner/recursive_bisection.hpp"
#include "util/exception.hpp"
#include "util/log.hpp"

#include <boost/assert.hpp>

#include <algorithm>
#include <bit>
#include <cstdint>
#include <limits>
#include <numeric>
#include <vector>

namespace osrm::contractor::cch
{
std::vector<NodeID> makeOrder(const std::filesystem::path &base_path,
                              const NodeID node_count,
                              const std::span<const Arc> arcs,
                              const OrderStrategy strategy,
                              const unsigned leaf_size)
{
    const bool grouped = strategy == OrderStrategy::CutGrouped ||

                         strategy == OrderStrategy::CutGroupedDirected;
    if (strategy != OrderStrategy::Lifted && strategy != OrderStrategy::Cut && !grouped)
        throw util::exception("CCH order: invalid order strategy");
    if (leaf_size < 4 || leaf_size > 512)
        throw util::exception("CCH order: leaf size must be between 4 and 512");
    if (node_count == SPECIAL_NODEID)
        throw util::exception("CCH order: invalid EBG node count");
    for (const auto &arc : arcs)
        if (arc.Source >= node_count || arc.Target >= node_count)
            throw util::exception("CCH order: arc endpoint outside EBG");
    if (node_count == 0)
        return {};

    const auto path = [&](const char *suffix)
    { return std::filesystem::path(base_path.string() + suffix); };
    std::vector<BisectionID> node_based_ids;
    {
        std::vector<util::Coordinate> coordinates;
        extractor::files::readNodeCoordinates(path(".osrm.nbg_nodes"), coordinates);
        if (coordinates.empty() || coordinates.size() >= SPECIAL_NODEID)
            throw util::exception("CCH order: invalid node-based node count");
        for (const auto &coordinate : coordinates)
            if (!coordinate.IsValid())
                throw util::exception("CCH order: invalid node coordinate");
        std::vector<extractor::CompressedNodeBasedGraphEdge> edges;
        extractor::files::readCompressedNodeBasedGraph(path(".osrm.cnbg"), edges);
        for (const auto &edge : edges)
            if (edge.source >= coordinates.size() || edge.target >= coordinates.size())
                throw util::exception("CCH order: CNBG endpoint outside coordinate array");
        std::sort(edges.begin(),
                  edges.end(),
                  [](const auto &lhs, const auto &rhs)
                  {
                      return lhs.source < rhs.source ||
                             (lhs.source == rhs.source && lhs.target < rhs.target);
                  });
        auto graph = partitioner::makeBisectionGraph(
            coordinates, partitioner::adaptToBisectionEdge(std::move(edges)));
        // Match the partitioner's topology-only defaults; terminal cells use node-ID order.
        partitioner::RecursiveBisection bisection(graph, leaf_size, 1.2, 0.25, 10, 1000);
        node_based_ids = bisection.BisectionIDs();
    }

    std::vector<BisectionID> ids(node_count);
    std::uint64_t bisection_identity = 14695981039346656037ULL;
    for (const auto id : node_based_ids)
        bisection_identity = (bisection_identity ^ id) * 1099511628211ULL;
    util::Log() << "CCH bisection identity: " << bisection_identity;

    const bool cut = strategy != OrderStrategy::Lifted;
    std::vector<NodeID> tails(cut ? node_count : 0, SPECIAL_NODEID);
    std::vector<NodeID> heads(cut ? node_count : 0, SPECIAL_NODEID);
    {
        std::vector<bool> assigned(node_count, false);
        const auto assign = [&](const NodeID node, const NodeID original, const NodeID head)
        {
            if (node >= node_count || original >= node_based_ids.size())
                throw util::exception("CCH order: invalid CNBG-to-EBG mapping");
            const auto id = node_based_ids[original];
            if (assigned[node] && ids[node] != id)
                throw util::exception("CCH order: conflicting CNBG-to-EBG mapping");
            if (cut)
            {
                if (assigned[node] && (tails[node] != original || heads[node] != head))
                    throw util::exception("CCH order: conflicting physical CNBG-to-EBG mapping");
                tails[node] = original;
                heads[node] = head;
            }
            ids[node] = id;
            assigned[node] = true;
        };
        std::vector<extractor::NBGToEBG> mapping;
        extractor::files::readNBGMapping(path(".osrm.cnbg_to_ebg"), mapping);
        for (const auto &entry : mapping)
        {
            if (entry.u >= node_based_ids.size() || entry.v >= node_based_ids.size())
                throw util::exception("CCH order: mapping endpoint outside CNBG");
            assign(entry.forward_ebg_node, entry.u, entry.v);
            if (entry.backward_ebg_node != SPECIAL_NODEID)
                assign(entry.backward_ebg_node, entry.v, entry.u);
        }
        if (std::find(assigned.begin(), assigned.end(), false) != assigned.end())
            throw util::exception("CCH order: incomplete CNBG-to-EBG mapping");
    }

    constexpr auto bits = std::numeric_limits<BisectionID>::digits;
    std::vector<std::uint8_t> depths(node_count, bits);
    std::vector<bool> right_to_left(grouped ? node_count : 0);
    if (!cut)
    {
        // ApplyBisection writes bit (bits - depth - 1); SCC prefixes are also MSB-first.
        // For every crossing, promote its right-side endpoint to the common-prefix separator.
        // Taking the shallowest demand makes every cross-child arc touch that separator or an
        // ancestor, irrespective of arc direction, processing order, parallel arcs, or weights.
        for (const auto &arc : arcs)
        {
            const auto difference = ids[arc.Source] ^ ids[arc.Target];
            if (difference == 0)
                continue;
            const auto depth = static_cast<std::uint8_t>(std::countl_zero(difference));
            const auto right = ids[arc.Source] > ids[arc.Target] ? arc.Source : arc.Target;
            depths[right] = std::min(depths[right], depth);
        }
    }
    else
    {
        for (const auto &arc : arcs)
            if (heads[arc.Source] != tails[arc.Target])
                throw util::exception(
                    "CCH order: EBG turn does not physically join CNBG endpoints");

        for (NodeID node = 0; node < node_count; ++node)
        {
            const auto tail_id = node_based_ids[tails[node]];
            const auto head_id = node_based_ids[heads[node]];
            const auto difference = tail_id ^ head_id;
            if (difference == 0)
                continue;
            depths[node] = static_cast<std::uint8_t>(std::countl_zero(difference));
            if (grouped)
                right_to_left[node] = tail_id > head_id;
        }

        // A physical turn crossing children must touch a cut state at this split or above.
        for (const auto &arc : arcs)
        {
            const auto difference = ids[arc.Source] ^ ids[arc.Target];
            if (difference != 0 &&
                std::min(depths[arc.Source], depths[arc.Target]) > std::countl_zero(difference))
                throw util::exception("CCH order: cut separator does not cover crossing turn");
        }
    }

    // A prefix subtree occupies a closed interval. Sort by its right end, descendants
    // before ancestors on ties: this is binary-tree postorder without allocating a trie.
    for (NodeID node = 0; node < node_count; ++node)
    {
        const auto depth = depths[node];
        const auto suffix =
            depth == bits ? BisectionID{0} : std::numeric_limits<BisectionID>::max() >> depth;
        ids[node] |= suffix;
    }
    std::vector<NodeID> order(node_count);
    std::iota(order.begin(), order.end(), NodeID{0});
    std::sort(order.begin(),
              order.end(),
              [&](const NodeID lhs, const NodeID rhs)
              {
                  if (ids[lhs] != ids[rhs])
                      return ids[lhs] < ids[rhs];
                  if (depths[lhs] != depths[rhs])
                      return depths[lhs] > depths[rhs];
                  if (grouped && depths[lhs] != bits && right_to_left[lhs] != right_to_left[rhs])
                      return !right_to_left[lhs];
                  return lhs < rhs;
              });
    if (strategy == OrderStrategy::CutGroupedDirected)
        refineDirectedLeafOrder(order, ids, depths, arcs);

    std::size_t separator_count = 0, separator_nodes = 0, maximum_separator = 0;
    std::size_t current_separator = 0;
    BisectionID previous_id = 0;
    std::uint8_t previous_depth = bits;
    for (const auto node : order)
    {
        if (depths[node] == bits)
            continue;
        ++separator_nodes;
        if (current_separator == 0 || ids[node] != previous_id || depths[node] != previous_depth)
        {
            ++separator_count;
            current_separator = 0;
        }
        ++current_separator;
        maximum_separator = std::max(maximum_separator, current_separator);
        previous_id = ids[node];
        previous_depth = depths[node];
    }
    const auto strategy_name = strategy == OrderStrategy::Lifted       ? "Lifted"
                               : strategy == OrderStrategy::Cut        ? "Cut"
                               : strategy == OrderStrategy::CutGrouped ? "CutGrouped"
                                                                       : "CutGroupedDirected";
    util::Log() << "CCH order " << strategy_name << ": " << separator_count << " separators, "
                << separator_nodes << " separator states, maximum separator " << maximum_separator;
    BOOST_ASSERT(order.size() == node_count);
    return order;
}
} // namespace osrm::contractor::cch
