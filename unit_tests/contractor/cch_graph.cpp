#include "contractor/cch_export.hpp"

#include <boost/test/unit_test.hpp>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <numeric>
#include <random>
#include <span>
#include <vector>

namespace
{
namespace cch = osrm::contractor::cch;

struct Metric
{
    std::vector<unsigned> Forward, Backward;
};

std::vector<Metric> exportMetrics(const cch::Topology &topology,
                                  const std::span<const cch::Arc> arcs,
                                  const std::span<const unsigned> weights,
                                  const std::vector<std::vector<bool>> &filters)
{
    // Test the records and masks the production exporter actually hands to the reader.
    std::vector<cch::Arc> indexed_arcs;
    std::vector<osrm::extractor::EdgeBasedEdge> records;
    std::vector<EdgeID> mapping;
    for (EdgeID i = 0; i < arcs.size(); ++i)
    {
        const auto &arc = arcs[i];
        indexed_arcs.push_back({arc.Source, arc.Target, i});
        mapping.push_back(i);
        records.emplace_back(arc.Source,
                             arc.Target,
                             i,
                             EdgeWeight{static_cast<int>(weights[i])},
                             EdgeDuration{1},
                             EdgeDistance{1},
                             true,
                             false);
    }
    const auto result = cch::exportNativeCH(topology, indexed_arcs, records, mapping, filters);
    BOOST_REQUIRE(result.has_value());
    const auto &graph = result->Metric.graph;
    BOOST_REQUIRE_EQUAL(graph.GetNumberOfNodes(), topology.numNodes());
    std::vector<NodeID> rank(topology.numNodes());
    for (NodeID i = 0; i < rank.size(); ++i)
        rank[topology.Order[i]] = i;
    std::vector<Metric> metrics;
    for (const auto &mask : result->Metric.edge_filter)
    {
        BOOST_REQUIRE_EQUAL(mask.size(), graph.GetNumberOfEdges());
        auto &metric = metrics.emplace_back();
        metric.Forward.assign(topology.numArcs(), cch::Infinity);
        metric.Backward.assign(topology.numArcs(), cch::Infinity);
        for (NodeID source = 0; source < graph.GetNumberOfNodes(); ++source)
            for (const auto edge : graph.GetAdjacentEdgeRange(source))
            {
                if (!mask[edge] || graph.GetTarget(edge) == source)
                    continue;
                const auto low = rank[source], high = rank[graph.GetTarget(edge)];
                BOOST_REQUIRE_LT(low, high);
                const auto begin = topology.UpHead.begin() + topology.UpFirstOut[low];
                const auto end = topology.UpHead.begin() + topology.UpFirstOut[low + 1];
                const auto pos = std::lower_bound(begin, end, high);
                BOOST_REQUIRE(pos != end && *pos == high);
                const auto &data = graph.GetEdgeData(edge);
                BOOST_REQUIRE_NE(data.forward, data.backward);
                auto &cost = (data.forward ? metric.Forward
                                           : metric.Backward)[pos - topology.UpHead.begin()];
                BOOST_REQUIRE_EQUAL(cost, cch::Infinity);
                cost = static_cast<unsigned>(from_alias<int>(data.weight));
            }
    }
    return metrics;
}

std::vector<unsigned> upwardDistances(const cch::Topology &topology,
                                      const std::vector<unsigned> &weights,
                                      const NodeID source)
{
    std::vector<unsigned> distances(topology.numNodes(), cch::Infinity);
    distances[source] = 0;
    for (NodeID node = 0; node < topology.numNodes(); ++node)
    {
        for (auto edge = topology.UpFirstOut[node]; edge < topology.UpFirstOut[node + 1]; ++edge)
        {
            const auto head = topology.UpHead[edge];
            distances[head] =
                std::min(distances[head], std::min(cch::Infinity, distances[node] + weights[edge]));
        }
    }
    return distances;
}

unsigned queryWeight(const cch::Topology &topology,
                     const Metric &metric,
                     const NodeID source,
                     const NodeID target)
{
    const auto forward = upwardDistances(topology, metric.Forward, source);
    const auto backward = upwardDistances(topology, metric.Backward, target);
    auto best = cch::Infinity;
    for (NodeID node = 0; node < topology.numNodes(); ++node)
        best = std::min(best, std::min(cch::Infinity, forward[node] + backward[node]));
    return best;
}

void checkAllPairs(const cch::Topology &topology,
                   const std::span<const cch::Arc> arcs,
                   const std::span<const unsigned> weights,
                   const Metric &metric)
{
    const auto node_count = topology.numNodes();
    std::vector<NodeID> rank(node_count);
    for (NodeID node = 0; node < node_count; ++node)
        rank[topology.Order[node]] = node;

    // Independent wide-integer Floyd-Warshall oracle on the original directed input.
    constexpr std::uint64_t unreachable = std::numeric_limits<std::uint64_t>::max() / 4;
    std::vector<std::vector<std::uint64_t>> distances(
        node_count, std::vector<std::uint64_t>(node_count, unreachable));
    for (NodeID node = 0; node < node_count; ++node)
        distances[node][node] = 0;
    for (std::size_t input = 0; input < arcs.size(); ++input)
    {
        if (weights[input] == cch::Infinity)
            continue;
        auto &distance = distances[rank[arcs[input].Source]][rank[arcs[input].Target]];
        distance = std::min(distance, static_cast<std::uint64_t>(weights[input]));
    }
    for (NodeID middle = 0; middle < node_count; ++middle)
    {
        // Before admitting `middle` as a witness, the oracle contains exactly the
        // lower-rank paths represented by this row's forward and backward metrics.
        for (auto edge = topology.UpFirstOut[middle]; edge < topology.UpFirstOut[middle + 1];
             ++edge)
        {
            const auto head = topology.UpHead[edge];
            BOOST_CHECK_EQUAL(metric.Forward[edge],
                              std::min<std::uint64_t>(cch::Infinity, distances[middle][head]));
            BOOST_CHECK_EQUAL(metric.Backward[edge],
                              std::min<std::uint64_t>(cch::Infinity, distances[head][middle]));
        }
        for (NodeID source = 0; source < node_count; ++source)
            for (NodeID target = 0; target < node_count; ++target)
                distances[source][target] =
                    std::min(distances[source][target],
                             distances[source][middle] + distances[middle][target]);
    }

    for (NodeID source = 0; source < node_count; ++source)
    {
        for (NodeID target = 0; target < node_count; ++target)
        {
            BOOST_TEST_CONTEXT("source rank=" << source << ", target rank=" << target)
            {
                const auto expected =
                    std::min<std::uint64_t>(cch::Infinity, distances[source][target]);
                BOOST_CHECK_EQUAL(queryWeight(topology, metric, source, target), expected);
            }
        }
    }
}
} // namespace

BOOST_AUTO_TEST_SUITE(cch_graph)

BOOST_AUTO_TEST_CASE(reject_invalid_order_and_endpoints)
{
    BOOST_CHECK(!cch::buildTopology({0, 0}, {}));
    BOOST_CHECK(!cch::buildTopology({0, 2}, {}));
    BOOST_CHECK(!cch::buildTopology({std::numeric_limits<NodeID>::max()}, {}));
    const std::vector<cch::Arc> invalid_source{{1, 0, 0}};
    const std::vector<cch::Arc> invalid_target{{0, 1, 0}};
    BOOST_CHECK(!cch::buildTopology({0}, invalid_source));
    BOOST_CHECK(!cch::buildTopology({0}, invalid_target));
    BOOST_CHECK(!cch::buildTopology({}, invalid_source));

    const auto empty = cch::buildTopology({}, {});
    BOOST_REQUIRE(empty.has_value());
    BOOST_CHECK_EQUAL(empty->numNodes(), 0u);
    BOOST_CHECK_EQUAL(empty->numArcs(), 0u);
    const auto metric = exportMetrics(*empty, {}, {}, {{}}).front();
    BOOST_CHECK(metric.Forward.empty());
    BOOST_CHECK(metric.Backward.empty());
}

BOOST_AUTO_TEST_CASE(parallel_arcs_close_and_reopen)
{
    const std::vector<cch::Arc> arcs{{0, 1, 42}, {0, 1, 42}, {1, 2, 7}, {1, 1, 99}};
    const auto topology = cch::buildTopology({1, 2, 0}, arcs);
    BOOST_REQUIRE(topology.has_value());
    BOOST_CHECK_EQUAL(topology->InputToUp[0], topology->InputToUp[1]);
    const std::vector<unsigned> original{9, 2, 3, 0};
    const std::vector<std::vector<bool>> filters{{true, true, true}};
    const auto initial = exportMetrics(*topology, arcs, original, filters).front();
    checkAllPairs(*topology, arcs, original, initial);
    BOOST_CHECK_EQUAL(queryWeight(*topology, initial, 2, 1), 5u);
    BOOST_CHECK_EQUAL(queryWeight(*topology, initial, 1, 2), cch::Infinity);

    const std::vector<unsigned> closed{cch::Infinity, cch::Infinity, 3, 0};
    const auto updated = exportMetrics(*topology, arcs, closed, filters).front();
    checkAllPairs(*topology, arcs, closed, updated);
    BOOST_CHECK_EQUAL(queryWeight(*topology, updated, 2, 1), cch::Infinity);

    const auto reopened = exportMetrics(*topology, arcs, original, filters).front();
    BOOST_CHECK(reopened.Forward == initial.Forward);
    BOOST_CHECK(reopened.Backward == initial.Backward);
}

BOOST_AUTO_TEST_CASE(seeded_directed_all_pairs)
{
    std::mt19937 random(9271);
    for (unsigned graph = 0; graph < 100; ++graph)
    {
        const unsigned node_count = 1 + random() % 18;
        std::vector<NodeID> order(node_count);
        std::iota(order.begin(), order.end(), NodeID{0});
        std::shuffle(order.begin(), order.end(), random);
        std::vector<cch::Arc> arcs;
        for (unsigned input = 0; input < node_count * node_count / 2; ++input)
            arcs.push_back({static_cast<NodeID>(random() % node_count),
                            static_cast<NodeID>(random() % node_count),
                            999});
        const auto topology = cch::buildTopology(order, arcs);
        BOOST_REQUIRE(topology.has_value());
        std::vector<std::vector<bool>> filters(2, std::vector<bool>(node_count, true));
        filters[1][random() % node_count] = false;
        for (unsigned window = 0; window < 3; ++window)
        {
            BOOST_TEST_CONTEXT("graph=" << graph << ", window=" << window)
            {
                std::vector<unsigned> weights(arcs.size());
                for (auto &weight : weights)
                    weight = random() % 5 == 0 ? cch::Infinity : 1 + random() % 100;
                const auto metrics = exportMetrics(*topology, arcs, weights, filters);
                BOOST_REQUIRE_EQUAL(metrics.size(), filters.size());
                checkAllPairs(*topology, arcs, weights, metrics[0]);
                for (EdgeID i = 0; i < arcs.size(); ++i)
                    if (!filters[1][arcs[i].Source] || !filters[1][arcs[i].Target])
                        weights[i] = cch::Infinity;
                checkAllPairs(*topology, arcs, weights, metrics[1]);
            }
        }
    }
}

BOOST_AUTO_TEST_SUITE_END()
